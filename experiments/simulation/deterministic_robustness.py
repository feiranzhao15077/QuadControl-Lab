"""Phase 6-6-2a deterministic attitude robustness experiments.

The eight fixed scenarios reuse the Phase 6-6-1 V1 closed-loop composition. They do not
change controller gains, physical models, scheduling, integration, baseline parameters,
or the explicit ``IDEAL_BENCHMARK`` observation source.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np

from controllers.reference import AttitudeReference
from core.contracts import ObservationSource
from core.params import QuadParams, SimulationParams, load_params, load_simulation_params
from core.state import QuadState, quaternion_from_euler_zyx
from experiments.simulation.baseline import (
    _build_closed_loop,
    _event_log,
    _plot_rows,
    _timeseries_rows,
    _write_csv,
)
from experiments.simulation.metrics import compute_attitude_metrics
from simulation.runner import ClosedLoopSimulationLog, SimulationSpec

__all__ = [
    "ROBUSTNESS_SCENARIOS",
    "RobustnessArtifacts",
    "RobustnessScenario",
    "run_robustness_scenario",
]

EXPERIMENT_SCHEMA_VERSION = "1.0.0"
INITIAL_ALTITUDE_M = 1.0


@dataclass(frozen=True, slots=True)
class RobustnessScenario:
    """One immutable member of the approved Phase 6-6-2a experiment matrix."""

    experiment_id: str
    scenario: str
    mode: Literal["hover", "attitude_step"]
    initial_roll_deg: float = 0.0
    initial_pitch_deg: float = 0.0
    initial_body_rate_x_radps: float = 0.0
    initial_body_rate_y_radps: float = 0.0
    reference_roll_deg: float = 0.0


ROBUSTNESS_SCENARIOS: tuple[RobustnessScenario, ...] = (
    RobustnessScenario("H-00", "hover_baseline", "hover"),
    RobustnessScenario("H-AR", "hover_initial_roll_plus_2_deg", "hover", initial_roll_deg=2.0),
    RobustnessScenario("H-AP", "hover_initial_pitch_plus_2_deg", "hover", initial_pitch_deg=2.0),
    RobustnessScenario(
        "H-WX",
        "hover_initial_roll_rate_plus_0_10_radps",
        "hover",
        initial_body_rate_x_radps=0.10,
    ),
    RobustnessScenario(
        "H-WY",
        "hover_initial_pitch_rate_plus_0_10_radps",
        "hover",
        initial_body_rate_y_radps=0.10,
    ),
    RobustnessScenario(
        "A-05",
        "roll_attitude_step_plus_5_deg",
        "attitude_step",
        reference_roll_deg=5.0,
    ),
    RobustnessScenario(
        "A-10",
        "roll_attitude_step_plus_10_deg",
        "attitude_step",
        reference_roll_deg=10.0,
    ),
    RobustnessScenario(
        "A-15",
        "roll_attitude_step_plus_15_deg",
        "attitude_step",
        reference_roll_deg=15.0,
    ),
)

_SCENARIOS_BY_ID = {scenario.experiment_id: scenario for scenario in ROBUSTNESS_SCENARIOS}


@dataclass(frozen=True, slots=True)
class RobustnessArtifacts:
    """Paths and in-memory result for one deterministic robustness run."""

    scenario: RobustnessScenario
    directory: Path
    configuration_json: Path
    events_json: Path
    timeseries_csv: Path
    plot_data_csv: Path
    log: ClosedLoopSimulationLog


def _scenario_inputs(
    scenario: RobustnessScenario,
) -> tuple[QuadState, AttitudeReference]:
    attitude = quaternion_from_euler_zyx(
        np.deg2rad(scenario.initial_roll_deg),
        np.deg2rad(scenario.initial_pitch_deg),
        0.0,
    )
    initial_state = QuadState(
        position_world_m=np.array([0.0, 0.0, INITIAL_ALTITUDE_M]),
        velocity_world_mps=np.zeros(3),
        attitude_wb=attitude,
        angular_velocity_body_radps=np.array(
            [
                scenario.initial_body_rate_x_radps,
                scenario.initial_body_rate_y_radps,
                0.0,
            ]
        ),
    )
    reference = AttitudeReference(
        q_ref_wb=quaternion_from_euler_zyx(
            np.deg2rad(scenario.reference_roll_deg), 0.0, 0.0
        )
    )
    return initial_state, reference


def _events(log: ClosedLoopSimulationLog) -> dict[str, Any]:
    events = _event_log(log)
    events["plant"] = [
        {
            "step_index": trace.step_index,
            "timestamp_s": trace.timestamp,
            "motor_state_limited": trace.plant_input.rotor_step.saturation.was_limited,
        }
        for trace in log.plant_steps
    ]
    return events


def run_robustness_scenario(
    *,
    scenario: RobustnessScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
    output_directory: Path,
    git_commit: str,
    simulation_params_sha256: str,
    duration_s: float | None = None,
) -> RobustnessArtifacts:
    """Run and export one member of the frozen Phase 6-6-2a matrix."""
    if scenario not in ROBUSTNESS_SCENARIOS:
        raise ValueError("scenario must be a frozen Phase 6-6-2a matrix member")
    initial_state, reference = _scenario_inputs(scenario)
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
        raise ValueError("robustness experiment requires complete simulation provenance")
    if any(
        trace.source != ObservationSource.IDEAL_BENCHMARK.value
        for trace in log.observations
    ):
        raise ValueError("robustness experiment requires IDEAL_BENCHMARK observations")

    output_directory.mkdir(parents=True, exist_ok=True)
    configuration_path = output_directory / "experiment.json"
    events_path = output_directory / "events.json"
    timeseries_path = output_directory / "timeseries.csv"
    plot_path = output_directory / "plot_data.csv"

    rows = _timeseries_rows(log)
    _write_csv(timeseries_path, rows)
    _write_csv(
        plot_path,
        _plot_rows(
            rows,
            dt_physics_s=simulation_params.dt_physics_s,
            log_rate_hz=simulation_params.log_rate_hz,
        ),
    )
    events_path.write_text(
        json.dumps(_events(log), indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    metrics = compute_attitude_metrics(
        timeseries_csv=timeseries_path,
        events_json=events_path,
        mode=scenario.mode,
        initial_position_world_m=initial_state.position_world_m,
    )

    configuration = {
        "experiment_schema_version": EXPERIMENT_SCHEMA_VERSION,
        "experiment_id": scenario.experiment_id,
        "phase": "6-6-2a",
        "scenario": scenario.scenario,
        "interpretation_limit": (
            "Finite-scenario simulation observation only; not proof of stability, "
            "robustness, guaranteed convergence, or real-flight applicability."
        ),
        "input": {
            "initial_condition_perturbation": {
                "roll_deg": scenario.initial_roll_deg,
                "pitch_deg": scenario.initial_pitch_deg,
                "body_rate_x_radps": scenario.initial_body_rate_x_radps,
                "body_rate_y_radps": scenario.initial_body_rate_y_radps,
            },
            "initial_state": initial_state.as_vector().tolist(),
            "attitude_reference": {
                "roll_deg": scenario.reference_roll_deg,
                "quaternion_wb": reference.q_ref_wb.tolist(),
            },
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
            "external_disturbance": "none",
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
    return RobustnessArtifacts(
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
    """Run one or all frozen Phase 6-6-2a scenarios from the repository root."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=("all", *_SCENARIOS_BY_ID),
        default="all",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("results/phase6_deterministic_robustness"),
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
        ROBUSTNESS_SCENARIOS
        if args.scenario == "all"
        else (_SCENARIOS_BY_ID[args.scenario],)
    )
    output_root = args.output_root
    if not output_root.is_absolute():
        output_root = repository / output_root
    for scenario in scenarios:
        artifacts = run_robustness_scenario(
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
