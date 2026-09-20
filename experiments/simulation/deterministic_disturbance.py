"""Phase 6-6-2b deterministic in-flight body-torque pulse experiments.

The frozen disturbance is an external Body FLU torque supplied through the existing
``EnvironmentForces`` interface. It never edits state, reference, motor command, mixer
output, observation, controller gains, or physical parameters.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from dataclasses import dataclass
from math import isfinite, sqrt
from pathlib import Path
from typing import Any

import numpy as np

from controllers.reference import AttitudeReference
from core.contracts import ObservationSource
from core.params import QuadParams, SimulationParams, load_params, load_simulation_params
from core.state import QuadState, quaternion_from_euler_zyx, stationary_state
from experiments.simulation.baseline import (
    _build_closed_loop,
    _event_log,
    _plot_rows,
    _timeseries_rows,
    _write_csv,
)
from experiments.simulation.metrics import compute_disturbance_metrics
from simulation.environment import EnvironmentForces
from simulation.runner import ClosedLoopSimulationLog, SimulationSpec

__all__ = [
    "DISTURBANCE_SCENARIOS",
    "PULSE_END_S",
    "PULSE_START_S",
    "PULSE_TORQUE_MAGNITUDE_NM",
    "BodyTorquePulse",
    "DisturbanceArtifacts",
    "DisturbanceScenario",
    "run_disturbance_scenario",
]

EXPERIMENT_SCHEMA_VERSION = "1.0.0"
INITIAL_ALTITUDE_M = 1.0
PULSE_START_S = 1.0
PULSE_END_S = 1.1
PULSE_TORQUE_MAGNITUDE_NM = 0.05


@dataclass(frozen=True, slots=True)
class DisturbanceScenario:
    """One immutable member of the approved minimal Phase 6-6-2b matrix."""

    experiment_id: str
    scenario: str
    disturbance_axis: str
    disturbance_sign: int
    torque_body_Nm: tuple[float, float, float]


DISTURBANCE_SCENARIOS: tuple[DisturbanceScenario, ...] = (
    DisturbanceScenario("T-00", "hover_no_disturbance", "none", 0, (0.0, 0.0, 0.0)),
    DisturbanceScenario(
        "T-RP",
        "positive_roll_torque_pulse",
        "body_x_roll",
        1,
        (PULSE_TORQUE_MAGNITUDE_NM, 0.0, 0.0),
    ),
    DisturbanceScenario(
        "T-PP",
        "positive_pitch_torque_pulse",
        "body_y_pitch",
        1,
        (0.0, PULSE_TORQUE_MAGNITUDE_NM, 0.0),
    ),
)

_SCENARIOS_BY_ID = {scenario.experiment_id: scenario for scenario in DISTURBANCE_SCENARIOS}


@dataclass(frozen=True, slots=True)
class BodyTorquePulse:
    """Pure deterministic environment model for one half-open Body FLU pulse window."""

    torque_body_Nm: np.ndarray
    start_time_s: float = PULSE_START_S
    end_time_s: float = PULSE_END_S

    def __post_init__(self) -> None:
        torque = np.asarray(self.torque_body_Nm, dtype=float)
        if torque.shape != (3,) or not np.all(np.isfinite(torque)):
            raise ValueError("torque_body_Nm must be a finite Body FLU three-vector")
        if not isfinite(self.start_time_s) or self.start_time_s < 0.0:
            raise ValueError("start_time_s must be finite and non-negative")
        if not isfinite(self.end_time_s) or self.end_time_s <= self.start_time_s:
            raise ValueError("end_time_s must be finite and greater than start_time_s")
        frozen = np.array(torque, dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "torque_body_Nm", frozen)

    def torque_at(self, time_s: float) -> np.ndarray:
        """Return a fresh torque vector, active exactly for ``start <= t < end``."""
        if not isfinite(time_s) or time_s < 0.0:
            raise ValueError("time_s must be finite and non-negative")
        if self.start_time_s <= time_s < self.end_time_s:
            return np.array(self.torque_body_Nm, dtype=float, copy=True)
        return np.zeros(3, dtype=float)

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        """Return zero World ENU force and the time-gated Body FLU torque."""
        if not isinstance(state, QuadState):
            raise TypeError("state must be a QuadState")
        return EnvironmentForces(
            force_world_N=np.zeros(3, dtype=float),
            torque_body_Nm=self.torque_at(time_s),
        )


@dataclass(frozen=True, slots=True)
class DisturbanceArtifacts:
    """Paths and in-memory result for one deterministic disturbance run."""

    scenario: DisturbanceScenario
    directory: Path
    configuration_json: Path
    events_json: Path
    timeseries_csv: Path
    plot_data_csv: Path
    log: ClosedLoopSimulationLog


def _authority_record(params: QuadParams) -> dict[str, float | str]:
    if params.control.rate is None:
        raise ValueError("disturbance experiment requires rate controller parameters")
    inertia_xy = min(params.body.inertia_kgm2.Ixx, params.body.inertia_kgm2.Iyy)
    controller_authority = params.control.rate.u_max_body_radps2 * inertia_xy
    thrust_max_rotor = (
        params.motor.thrust_coefficient_kT_N_per_radps2
        * params.motor.omega_max_radps**2
    )
    arm_projection = params.frame.arm_length_m / sqrt(2.0)
    physical_authority = 2.0 * thrust_max_rotor * arm_projection
    if controller_authority <= PULSE_TORQUE_MAGNITUDE_NM:
        raise ValueError("frozen pulse torque must remain below controller torque authority")
    return {
        "selection": (
            "Preselected from the existing 0.05 N*m hover mixer-feasibility regression; "
            "not selected by an amplitude sweep."
        ),
        "controller_roll_pitch_authority_Nm": controller_authority,
        "physical_roll_pitch_authority_Nm": physical_authority,
        "pulse_fraction_of_controller_authority": (
            PULSE_TORQUE_MAGNITUDE_NM / controller_authority
        ),
        "pulse_fraction_of_physical_authority": (
            PULSE_TORQUE_MAGNITUDE_NM / physical_authority
        ),
    }


def _events(
    log: ClosedLoopSimulationLog,
    *,
    scenario: DisturbanceScenario,
    pulse: BodyTorquePulse,
    dt_physics_s: float,
) -> dict[str, Any]:
    events = _event_log(log)
    events["plant"] = [
        {
            "step_index": trace.step_index,
            "timestamp_s": trace.timestamp,
            "motor_state_limited": trace.plant_input.rotor_step.saturation.was_limited,
        }
        for trace in log.plant_steps
    ]
    events["disturbance"] = {
        "axis": scenario.disturbance_axis,
        "sign": scenario.disturbance_sign,
        "torque_body_Nm": pulse.torque_body_Nm.tolist(),
        "pulse_start_s": pulse.start_time_s,
        "pulse_end_s": pulse.end_time_s,
        "active_physics_step_count": sum(
            bool(np.any(pulse.torque_at(index * dt_physics_s)))
            for index in range(len(log.simulation.outcomes))
        ),
    }
    return events


def _add_disturbance_columns(
    rows: list[dict[str, Any]], pulse: BodyTorquePulse
) -> None:
    for row in rows:
        torque = pulse.torque_at(float(row["step_start_time_s"]))
        row["disturbance_torque_x_body_Nm"] = float(torque[0])
        row["disturbance_torque_y_body_Nm"] = float(torque[1])
        row["disturbance_torque_z_body_Nm"] = float(torque[2])


def _disturbance_plot_rows(
    rows: list[dict[str, Any]],
    *,
    dt_physics_s: float,
    log_rate_hz: float,
) -> list[dict[str, Any]]:
    plot_rows = _plot_rows(
        rows,
        dt_physics_s=dt_physics_s,
        log_rate_hz=log_rate_hz,
    )
    by_time = {float(row["state_time_s"]): row for row in rows}
    for plot_row in plot_rows:
        source = by_time[float(plot_row["state_time_s"])]
        for axis in ("x", "y", "z"):
            field = f"disturbance_torque_{axis}_body_Nm"
            plot_row[field] = source[field]
    return plot_rows


def run_disturbance_scenario(
    *,
    scenario: DisturbanceScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
    output_directory: Path,
    git_commit: str,
    simulation_params_sha256: str,
    duration_s: float | None = None,
) -> DisturbanceArtifacts:
    """Run and export one member of the frozen Phase 6-6-2b matrix."""
    if scenario not in DISTURBANCE_SCENARIOS:
        raise ValueError("scenario must be a frozen Phase 6-6-2b matrix member")
    selected_duration = (
        simulation_params.duration_s if duration_s is None else float(duration_s)
    )
    if selected_duration <= PULSE_END_S:
        raise ValueError("experiment duration must extend beyond the pulse end")

    pulse = BodyTorquePulse(torque_body_Nm=np.array(scenario.torque_body_Nm))
    initial_state = stationary_state(altitude_m=INITIAL_ALTITUDE_M)
    reference = AttitudeReference(q_ref_wb=quaternion_from_euler_zyx(0.0, 0.0, 0.0))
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
        environment=pulse,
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
        raise ValueError("disturbance experiment requires complete simulation provenance")
    if any(
        trace.source != ObservationSource.IDEAL_BENCHMARK.value
        for trace in log.observations
    ):
        raise ValueError("disturbance experiment requires IDEAL_BENCHMARK observations")

    output_directory.mkdir(parents=True, exist_ok=True)
    configuration_path = output_directory / "experiment.json"
    events_path = output_directory / "events.json"
    timeseries_path = output_directory / "timeseries.csv"
    plot_path = output_directory / "plot_data.csv"

    rows = _timeseries_rows(log)
    _add_disturbance_columns(rows, pulse)
    _write_csv(timeseries_path, rows)
    _write_csv(
        plot_path,
        _disturbance_plot_rows(
            rows,
            dt_physics_s=simulation_params.dt_physics_s,
            log_rate_hz=simulation_params.log_rate_hz,
        ),
    )
    events_path.write_text(
        json.dumps(
            _events(
                log,
                scenario=scenario,
                pulse=pulse,
                dt_physics_s=simulation_params.dt_physics_s,
            ),
            indent=2,
            sort_keys=True,
        )
        + "\n",
        encoding="utf-8",
    )
    metrics = compute_disturbance_metrics(
        timeseries_csv=timeseries_path,
        events_json=events_path,
        initial_position_world_m=initial_state.position_world_m,
        disturbance_end_s=PULSE_END_S,
    )

    configuration = {
        "experiment_schema_version": EXPERIMENT_SCHEMA_VERSION,
        "experiment_id": scenario.experiment_id,
        "phase": "6-6-2b",
        "scenario": scenario.scenario,
        "interpretation_limit": (
            "Finite deterministic torque-pulse simulation observation only; not proof "
            "of disturbance stability, robustness, guaranteed recovery, or real-flight "
            "applicability."
        ),
        "disturbance": {
            "axis": scenario.disturbance_axis,
            "sign": scenario.disturbance_sign,
            "torque_magnitude_Nm": float(np.linalg.norm(pulse.torque_body_Nm)),
            "torque_body_Nm": pulse.torque_body_Nm.tolist(),
            "pulse_start_s": PULSE_START_S,
            "pulse_end_s": PULSE_END_S,
            "pulse_duration_s": PULSE_END_S - PULSE_START_S,
            "frame": "Body FLU",
            "authority_basis": _authority_record(params),
        },
        "input": {
            "initial_state": initial_state.as_vector().tolist(),
            "attitude_reference_q_wb": reference.q_ref_wb.tolist(),
            "collective_thrust_N": (
                params.body.mass_kg * params.environment.gravity_mps2
            ),
        },
        "fixed_parameters": {
            "dt_physics_s": spec.dt_physics_s,
            "physics_rate_hz": 1.0 / spec.dt_physics_s,
            "dt_control_s": spec.dt_control_s,
            "control_rate_hz": simulation_params.control_rate_hz,
            "dt_observation_s": spec.dt_sensor_s,
            "observation_rate_hz": 1.0 / spec.dt_sensor_s,
            "duration_s": spec.duration_s,
            "integrator": simulation_params.integrator_method.value,
            "integrator_fixed_step": simulation_params.integrator_fixed_step,
            "renormalise_quaternion": simulation_params.renormalise_quaternion,
            "random_seed": simulation_params.random_seed,
            "observation_source": ObservationSource.IDEAL_BENCHMARK.value,
            "rotor_time_constant_s": 0.0,
            "actuator_policy": "HOLD_LAST_VALID_COMMAND",
        },
        "controller_config_identity": {
            "pipeline": "ControllerPipeline(AttitudeController,RateController)",
            "quad_params_schema_version": params.meta.schema_version,
            "quad_params_sha256": params.provenance.source_sha256,
            "simulation_baseline_id": simulation_params.baseline_id,
        },
        "provenance": {
            "git_commit": git_commit,
            "parameter_hash": params.provenance.source_sha256,
            "quad_params_path": "configs/quad_params.yaml",
            "quad_params_sha256": params.provenance.source_sha256,
            "simulation_params_path": "configs/simulation_params.yaml",
            "simulation_params_sha256": simulation_params_sha256,
            "simulation_baseline_id": simulation_params.baseline_id,
        },
        "artifacts": {
            "events_json": events_path.name,
            "timeseries_csv": timeseries_path.name,
            "plot_data_csv": plot_path.name,
        },
        "metric_summary": metrics,
    }
    configuration_path.write_text(
        json.dumps(configuration, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return DisturbanceArtifacts(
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
    """Run one or all frozen Phase 6-6-2b scenarios from the repository root."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=("all", *_SCENARIOS_BY_ID),
        default="all",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("results/phase6_deterministic_disturbance"),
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
        DISTURBANCE_SCENARIOS
        if args.scenario == "all"
        else (_SCENARIOS_BY_ID[args.scenario],)
    )
    output_root = args.output_root
    if not output_root.is_absolute():
        output_root = repository / output_root
    for scenario in scenarios:
        artifacts = run_disturbance_scenario(
            scenario=scenario,
            params=params,
            simulation_params=simulation_params,
            output_directory=output_root / scenario.experiment_id,
            git_commit=commit,
            simulation_params_sha256=simulation_hash,
        )
        print(f"{scenario.experiment_id}: {artifacts.directory}")
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI boundary
    raise SystemExit(main())
