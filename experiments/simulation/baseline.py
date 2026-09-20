"""Phase 6-6-1 hover and attitude-step baseline experiments.

This module is an experiment composition root. It calls the existing V1 closed loop and
exports its traces; it does not define a controller, integrator, mixer, motor model, or
rigid-body equation. The two scenarios are evidence baselines, not stability proofs.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path
from typing import Any

import numpy as np

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AttitudeReference
from core.contracts import (
    ActuatorDecisionContext,
    ControllerObservation,
    ObservationSource,
    V1ActuatorPolicy,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationFailure, AllocationResult, allocate, rotor_positions_body_m
from core.motor import hover_rotor_speed_squared_radps2
from core.params import QuadParams, SimulationParams, load_params, load_simulation_params
from core.state import QuadState, quaternion_from_euler_zyx, stationary_state
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import EnvironmentModelProtocol, NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)
from simulation.runner import (
    ClosedLoopSimulationLog,
    SimulationPlant,
    SimulationRunner,
    SimulationSpec,
    V1ClosedLoopRunner,
)

__all__ = ["BaselineArtifacts", "BaselineScenario", "run_baseline_scenario"]

EXPERIMENT_SCHEMA_VERSION = "1.0.0"
INITIAL_ALTITUDE_M = 1.0
ATTITUDE_STEP_ROLL_RAD = float(np.deg2rad(10.0))


class BaselineScenario(StrEnum):
    """The two scenarios authorized by Phase 6-6-1."""

    HOVER = "hover"
    ATTITUDE_STEP = "attitude_step"


@dataclass(frozen=True, slots=True)
class BaselineArtifacts:
    """Paths and in-memory result produced by one experiment run."""

    scenario: BaselineScenario
    directory: Path
    configuration_json: Path
    events_json: Path
    timeseries_csv: Path
    plot_data_csv: Path
    log: ClosedLoopSimulationLog


def _build_closed_loop(
    *,
    params: QuadParams,
    simulation_params: SimulationParams,
    reference: AttitudeReference,
    environment: EnvironmentModelProtocol | None = None,
) -> V1ClosedLoopRunner:
    if params.control.attitude is None or params.control.rate is None:
        raise ValueError("baseline experiment requires attitude and rate controller parameters")

    dt_control_s = 1.0 / simulation_params.control_rate_hz
    controller = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=dt_control_s,
        ),
    )
    hover_n = hover_rotor_speed_squared_radps2(params)
    initial_rotors = RotorState.from_command(
        RotorCommand(
            rotor_speed_squared_radps2=np.full(params.frame.rotor_count, hover_n)
        )
    )
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0)),
        initial_rotor_state=initial_rotors,
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance() if environment is None else environment,
    )
    return V1ClosedLoopRunner(
        runner=SimulationRunner(
            integrator=RungeKutta4Integrator(
                renormalise_quaternion=simulation_params.renormalise_quaternion
            )
        ),
        controller=controller,
        plant=plant,
        params=params,
        attitude_reference=reference,
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        observation_factory=lambda state, timestamp: ControllerObservation(
            state=state,
            timestamp=timestamp,
            validity=True,
            source=ObservationSource.IDEAL_BENCHMARK,
        ),
        observation_adapter=ObservationAdapter(),
        allocator=allocate,
        actuator_policy=V1ActuatorPolicy(
            command_factory=lambda values: RotorCommand(
                rotor_speed_squared_radps2=values
            )
        ),
        actuator_context_factory=lambda step_index, time_s: ActuatorDecisionContext(
            step_index=step_index,
            time_s=time_s,
        ),
    )


def _scenario_definition(
    scenario: BaselineScenario,
) -> tuple[QuadState, AttitudeReference]:
    initial_state = stationary_state(altitude_m=INITIAL_ALTITUDE_M)
    if scenario is BaselineScenario.HOVER:
        reference_q = quaternion_from_euler_zyx(0.0, 0.0, 0.0)
    elif scenario is BaselineScenario.ATTITUDE_STEP:
        reference_q = quaternion_from_euler_zyx(ATTITUDE_STEP_ROLL_RAD, 0.0, 0.0)
    else:  # pragma: no cover - exhaustive enum guard
        raise ValueError(f"unsupported baseline scenario: {scenario!r}")
    return initial_state, AttitudeReference(q_ref_wb=reference_q)


def _allocation_record(outcome: object) -> dict[str, Any]:
    if isinstance(outcome, AllocationResult):
        return {
            "kind": "AllocationResult",
            "status": outcome.status,
            "alpha": float(outcome.alpha),
            "failure_reason": None,
            "violation_index": list(outcome.violation_index),
        }
    if isinstance(outcome, AllocationFailure):
        return {
            "kind": "AllocationFailure",
            "status": "failure",
            "alpha": None,
            "failure_reason": outcome.failure_reason.value,
            "violation_index": list(outcome.violation_index),
        }
    raise TypeError("closed-loop trace contains an unknown allocation outcome")


def _event_log(log: ClosedLoopSimulationLog) -> dict[str, Any]:
    observations = [
        {
            "step_index": trace.step_index,
            "timestamp_s": trace.timestamp,
            "source": trace.source,
            "validity": trace.validity,
        }
        for trace in log.observations
    ]
    controls = []
    for control_trace in log.controls:
        alpha = control_trace.control_step.command.alpha_ref_body_radps2
        controls.append(
            {
                "step_index": control_trace.step_index,
                "timestamp_s": control_trace.timestamp,
                "reference_q_wb": control_trace.reference.q_ref_wb.tolist(),
                "omega_reference_body_radps": (
                    control_trace.control_step.command.omega_ref_body_radps.tolist()
                ),
                "alpha_reference_body_radps2": (
                    None if alpha is None else alpha.tolist()
                ),
                "requested_thrust_N": control_trace.control_step.wrench.total_thrust_N,
                "requested_torque_body_Nm": (
                    control_trace.control_step.wrench.torque_body_Nm.tolist()
                ),
                "attitude_saturated": [
                    str(value)
                    for value in control_trace.control_step.attitude_saturated
                ],
                "rate_saturated": [
                    str(value) for value in control_trace.control_step.rate_saturated
                ],
            }
        )
    actuators = []
    for actuator_trace in log.actuators:
        command = actuator_trace.decision.command
        actuators.append(
            {
                "step_index": actuator_trace.step_index,
                "decision_status": str(actuator_trace.decision.status),
                "decision_reason": (
                    None
                    if actuator_trace.decision.reason is None
                    else str(actuator_trace.decision.reason)
                ),
                "rotor_command_radps2": (
                    None
                    if command is None
                    else command.rotor_speed_squared_radps2.tolist()
                ),
                "allocation": _allocation_record(
                    actuator_trace.allocation_outcome
                ),
            }
        )
    return {
        "observations": observations,
        "controls": controls,
        "actuators": actuators,
    }


def _timeseries_rows(log: ClosedLoopSimulationLog) -> list[dict[str, Any]]:
    observations = {trace.step_index: trace for trace in log.observations}
    controls = {trace.step_index: trace for trace in log.controls}
    actuators = {trace.step_index: trace for trace in log.actuators}
    plant_steps = {trace.step_index: trace for trace in log.plant_steps}

    current_observation = None
    current_control = None
    current_actuator = None
    rows: list[dict[str, Any]] = []
    for outcome in log.simulation.outcomes:
        step_index = outcome.step.step_index
        observation_updated = step_index in observations
        control_updated = step_index in controls
        actuator_updated = step_index in actuators
        current_observation = observations.get(step_index, current_observation)
        current_control = controls.get(step_index, current_control)
        current_actuator = actuators.get(step_index, current_actuator)
        plant = plant_steps[step_index]
        if current_observation is None or current_control is None or current_actuator is None:
            raise ValueError("baseline log is missing the initial closed-loop boundary events")

        state = QuadState.from_vector(outcome.state)
        control_step = current_control.control_step
        alpha_command = control_step.command.alpha_ref_body_radps2
        alpha = (
            np.zeros(3, dtype=float)
            if alpha_command is None
            else alpha_command
        )
        allocation = _allocation_record(current_actuator.allocation_outcome)
        row: dict[str, Any] = {
            "step_index": step_index,
            "step_start_time_s": outcome.step.time_s,
            "state_time_s": outcome.step.time_s + outcome.step.dt_physics_s,
            "position_x_world_m": float(state.position_world_m[0]),
            "position_y_world_m": float(state.position_world_m[1]),
            "position_z_world_m": float(state.position_world_m[2]),
            "velocity_x_world_mps": float(state.velocity_world_mps[0]),
            "velocity_y_world_mps": float(state.velocity_world_mps[1]),
            "velocity_z_world_mps": float(state.velocity_world_mps[2]),
            "quaternion_w": float(state.attitude_wb[0]),
            "quaternion_x": float(state.attitude_wb[1]),
            "quaternion_y": float(state.attitude_wb[2]),
            "quaternion_z": float(state.attitude_wb[3]),
            "angular_velocity_x_body_radps": float(
                state.angular_velocity_body_radps[0]
            ),
            "angular_velocity_y_body_radps": float(
                state.angular_velocity_body_radps[1]
            ),
            "angular_velocity_z_body_radps": float(
                state.angular_velocity_body_radps[2]
            ),
            "reference_quaternion_w": float(current_control.reference.q_ref_wb[0]),
            "reference_quaternion_x": float(current_control.reference.q_ref_wb[1]),
            "reference_quaternion_y": float(current_control.reference.q_ref_wb[2]),
            "reference_quaternion_z": float(current_control.reference.q_ref_wb[3]),
            "command_omega_x_body_radps": float(
                control_step.command.omega_ref_body_radps[0]
            ),
            "command_omega_y_body_radps": float(
                control_step.command.omega_ref_body_radps[1]
            ),
            "command_omega_z_body_radps": float(
                control_step.command.omega_ref_body_radps[2]
            ),
            "command_alpha_x_body_radps2": float(alpha[0]),
            "command_alpha_y_body_radps2": float(alpha[1]),
            "command_alpha_z_body_radps2": float(alpha[2]),
            "requested_thrust_N": float(control_step.wrench.total_thrust_N),
            "requested_torque_x_body_Nm": float(control_step.wrench.torque_body_Nm[0]),
            "requested_torque_y_body_Nm": float(control_step.wrench.torque_body_Nm[1]),
            "requested_torque_z_body_Nm": float(control_step.wrench.torque_body_Nm[2]),
            "allocation_status": allocation["status"],
            "allocation_alpha": allocation["alpha"],
            "allocation_failure_reason": allocation["failure_reason"],
            "actuator_decision_status": str(current_actuator.decision.status),
            "motor_state_limited": plant.plant_input.rotor_step.saturation.was_limited,
            "observation_timestamp_s": current_observation.timestamp,
            "observation_source": current_observation.source,
            "observation_updated": observation_updated,
            "control_updated": control_updated,
            "actuator_updated": actuator_updated,
            "quaternion_norm_error_before": outcome.quaternion_norm_error_before,
            "quaternion_norm_error_after": outcome.quaternion_norm_error_after,
        }
        for index, command in enumerate(plant.command.rotor_speed_squared_radps2):
            row[f"rotor_{index}_command_radps2"] = float(command)
        for index, speed in enumerate(
            plant.plant_input.rotor_step.state.rotor_speed_radps
        ):
            row[f"rotor_{index}_state_radps"] = float(speed)
        rows.append(row)
    return rows


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError("cannot export an empty baseline time series")
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _plot_rows(
    rows: list[dict[str, Any]], *, dt_physics_s: float, log_rate_hz: float
) -> list[dict[str, Any]]:
    stride_float = 1.0 / (dt_physics_s * log_rate_hz)
    stride = round(stride_float)
    if stride < 1 or not np.isclose(stride_float, stride, rtol=1e-12, atol=0.0):
        raise ValueError("log_rate_hz must divide the physics rate exactly")
    selected = rows[stride - 1 :: stride]
    if not selected or selected[-1] is not rows[-1]:
        selected = [*selected, rows[-1]]
    fields = (
        "state_time_s",
        "position_z_world_m",
        "quaternion_w",
        "quaternion_x",
        "quaternion_y",
        "quaternion_z",
        "reference_quaternion_w",
        "reference_quaternion_x",
        "reference_quaternion_y",
        "reference_quaternion_z",
        "angular_velocity_x_body_radps",
        "angular_velocity_y_body_radps",
        "angular_velocity_z_body_radps",
        "requested_torque_x_body_Nm",
        "requested_torque_y_body_Nm",
        "requested_torque_z_body_Nm",
        "allocation_status",
    )
    return [{field: row[field] for field in fields} for row in selected]


def _summary(rows: list[dict[str, Any]]) -> dict[str, Any]:
    final = rows[-1]
    return {
        "physics_steps": len(rows),
        "final_state_time_s": final["state_time_s"],
        "final_position_world_m": [
            final["position_x_world_m"],
            final["position_y_world_m"],
            final["position_z_world_m"],
        ],
        "final_velocity_world_mps": [
            final["velocity_x_world_mps"],
            final["velocity_y_world_mps"],
            final["velocity_z_world_mps"],
        ],
        "final_quaternion_wb": [
            final["quaternion_w"],
            final["quaternion_x"],
            final["quaternion_y"],
            final["quaternion_z"],
        ],
        "max_quaternion_norm_error_before": max(
            float(row["quaternion_norm_error_before"]) for row in rows
        ),
        "allocation_failure_count": sum(
            row["allocation_status"] == "failure" for row in rows
        ),
        "motor_limiting_step_count": sum(
            bool(row["motor_state_limited"]) for row in rows
        ),
    }


def run_baseline_scenario(
    *,
    scenario: BaselineScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
    output_directory: Path,
    git_commit: str,
    simulation_params_sha256: str,
    duration_s: float | None = None,
) -> BaselineArtifacts:
    """Run and export one frozen Phase 6-6-1 baseline scenario."""
    if not isinstance(scenario, BaselineScenario):
        raise TypeError("scenario must be a BaselineScenario")
    initial_state, reference = _scenario_definition(scenario)
    selected_duration = (
        simulation_params.duration_s if duration_s is None else float(duration_s)
    )
    dt_control_s = 1.0 / simulation_params.control_rate_hz
    spec = SimulationSpec(
        dt_physics_s=simulation_params.dt_physics_s,
        dt_control_s=dt_control_s,
        dt_sensor_s=dt_control_s,
        duration_s=selected_duration,
    )
    closed_loop = _build_closed_loop(
        params=params,
        simulation_params=simulation_params,
        reference=reference,
    )
    log = closed_loop.run(
        spec=spec,
        initial_state=initial_state,
        random_seed=simulation_params.random_seed,
        quad_params_sha256=params.provenance.source_sha256,
        simulation_params_sha256=simulation_params_sha256,
        git_commit=git_commit,
    )
    if not log.simulation.provenance_complete:
        raise ValueError("baseline experiment requires complete simulation provenance")
    if any(trace.source != ObservationSource.IDEAL_BENCHMARK.value for trace in log.observations):
        raise ValueError("baseline experiment requires explicit IDEAL_BENCHMARK observations")

    output_directory.mkdir(parents=True, exist_ok=True)
    configuration_path = output_directory / "experiment.json"
    events_path = output_directory / "events.json"
    timeseries_path = output_directory / "timeseries.csv"
    plot_path = output_directory / "plot_data.csv"

    rows = _timeseries_rows(log)
    plot_rows = _plot_rows(
        rows,
        dt_physics_s=simulation_params.dt_physics_s,
        log_rate_hz=simulation_params.log_rate_hz,
    )
    _write_csv(timeseries_path, rows)
    _write_csv(plot_path, plot_rows)
    events_path.write_text(
        json.dumps(_event_log(log), indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )

    configuration = {
        "experiment_schema_version": EXPERIMENT_SCHEMA_VERSION,
        "experiment_id": f"phase6-6-1-{scenario.value}",
        "scenario": scenario.value,
        "interpretation_limit": (
            "Finite-scenario simulation evidence only; not a stability proof or "
            "real-flight validation."
        ),
        "input": {
            "initial_state": initial_state.as_vector().tolist(),
            "attitude_reference_q_wb": reference.q_ref_wb.tolist(),
            "collective_thrust_N": (
                params.body.mass_kg * params.environment.gravity_mps2
            ),
        },
        "fixed_parameters": {
            "dt_physics_s": spec.dt_physics_s,
            "dt_control_s": spec.dt_control_s,
            "dt_sensor_s": spec.dt_sensor_s,
            "duration_s": spec.duration_s,
            "integrator": simulation_params.integrator_method.value,
            "integrator_fixed_step": simulation_params.integrator_fixed_step,
            "renormalise_quaternion": simulation_params.renormalise_quaternion,
            "random_seed": simulation_params.random_seed,
            "observation_source": ObservationSource.IDEAL_BENCHMARK.value,
            "rotor_time_constant_s": 0.0,
            "external_disturbance": "none",
            "actuator_policy": "HOLD_LAST_VALID_COMMAND",
        },
        "provenance": {
            "git_commit": git_commit,
            "quad_params_path": "configs/quad_params.yaml",
            "quad_params_sha256": params.provenance.source_sha256,
            "quad_params_schema_version": params.meta.schema_version,
            "simulation_params_path": "configs/simulation_params.yaml",
            "simulation_params_sha256": simulation_params_sha256,
            "simulation_baseline_id": simulation_params.baseline_id,
        },
        "artifacts": {
            "events_json": events_path.name,
            "timeseries_csv": timeseries_path.name,
            "plot_data_csv": plot_path.name,
        },
        "summary": _summary(rows),
    }
    configuration_path.write_text(
        json.dumps(configuration, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return BaselineArtifacts(
        scenario=scenario,
        directory=output_directory,
        configuration_json=configuration_path,
        events_json=events_path,
        timeseries_csv=timeseries_path,
        plot_data_csv=plot_path,
        log=log,
    )


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _git_commit(repository: Path) -> str:
    return subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=repository,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def main() -> int:
    """Run one or both approved baseline scenarios from the repository root."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=("all", *(item.value for item in BaselineScenario)),
        default="all",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("results/phase6_baseline"),
    )
    args = parser.parse_args()

    repository = Path(__file__).resolve().parents[2]
    quad_path = repository / "configs" / "quad_params.yaml"
    simulation_path = repository / "configs" / "simulation_params.yaml"
    params = load_params(quad_path)
    simulation_params = load_simulation_params(simulation_path)
    commit = _git_commit(repository)
    simulation_hash = _sha256(simulation_path)
    scenarios = (
        tuple(BaselineScenario)
        if args.scenario == "all"
        else (BaselineScenario(args.scenario),)
    )
    output_root = args.output_root
    if not output_root.is_absolute():
        output_root = repository / output_root
    for scenario in scenarios:
        artifacts = run_baseline_scenario(
            scenario=scenario,
            params=params,
            simulation_params=simulation_params,
            output_directory=output_root / scenario.value,
            git_commit=commit,
            simulation_params_sha256=simulation_hash,
        )
        print(f"{scenario.value}: {artifacts.directory}")
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI boundary
    raise SystemExit(main())
