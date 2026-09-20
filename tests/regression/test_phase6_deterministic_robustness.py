"""Regression contracts for Phase 6-6-2a deterministic attitude experiments."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from core.params import QuadParams, SimulationParams
from experiments.simulation.deterministic_robustness import (
    ROBUSTNESS_SCENARIOS,
    RobustnessScenario,
    run_robustness_scenario,
)
from experiments.simulation.metrics import (
    SETTLING_TOLERANCE_RAD,
    continuous_settling_time_s,
    quaternion_geodesic_error_rad,
)

pytestmark = pytest.mark.regression

TEST_DURATION_S = 0.02
SIMULATION_HASH = "c" * 64
GIT_COMMIT = "phase6-deterministic-robustness-test"


def _scenario(experiment_id: str) -> RobustnessScenario:
    return next(item for item in ROBUSTNESS_SCENARIOS if item.experiment_id == experiment_id)


def _run(
    directory: Path,
    *,
    scenario: RobustnessScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
):
    return run_robustness_scenario(
        scenario=scenario,
        params=params,
        simulation_params=simulation_params,
        output_directory=directory,
        git_commit=GIT_COMMIT,
        simulation_params_sha256=SIMULATION_HASH,
        duration_s=TEST_DURATION_S,
    )


def test_experiment_matrix_ids_and_parameters_are_frozen() -> None:
    assert [item.experiment_id for item in ROBUSTNESS_SCENARIOS] == [
        "H-00",
        "H-AR",
        "H-AP",
        "H-WX",
        "H-WY",
        "A-05",
        "A-10",
        "A-15",
    ]
    assert _scenario("H-AR").initial_roll_deg == 2.0
    assert _scenario("H-AP").initial_pitch_deg == 2.0
    assert _scenario("H-WX").initial_body_rate_x_radps == 0.10
    assert _scenario("H-WY").initial_body_rate_y_radps == 0.10
    assert [
        _scenario(item).reference_roll_deg for item in ("A-05", "A-10", "A-15")
    ] == [5.0, 10.0, 15.0]


def test_matrix_contains_no_noise_fault_or_monte_carlo_experiment() -> None:
    matrix_text = " ".join(
        f"{item.experiment_id} {item.scenario}" for item in ROBUSTNESS_SCENARIOS
    ).lower()
    assert "noise" not in matrix_text
    assert "fault" not in matrix_text
    assert "monte" not in matrix_text


def test_quaternion_geodesic_metric_is_sign_invariant_and_zero_for_identity() -> None:
    quaternion = np.array([0.5, 0.5, 0.5, 0.5])
    assert quaternion_geodesic_error_rad(quaternion, quaternion) == 0.0
    assert quaternion_geodesic_error_rad(quaternion, -quaternion) == 0.0


def test_settling_requires_continuous_membership_through_end() -> None:
    times = [0.1, 0.2, 0.3, 0.4]
    errors = [0.25, 0.0, 2.0 * SETTLING_TOLERANCE_RAD, 0.0]
    settling_time, not_settled = continuous_settling_time_s(times, errors)
    assert settling_time == 0.4
    assert not not_settled


def test_unsettled_window_returns_null_with_explicit_status() -> None:
    settling_time, not_settled = continuous_settling_time_s(
        [0.1, 0.2, 0.3],
        [0.0, 0.0, 2.0 * SETTLING_TOLERANCE_RAD],
    )
    assert settling_time is None
    assert not_settled


def test_run_records_explicit_source_full_rate_metrics_and_event_counts(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    artifacts = _run(
        tmp_path / "H-AR",
        scenario=_scenario("H-AR"),
        params=params,
        simulation_params=simulation_params,
    )
    configuration = json.loads(artifacts.configuration_json.read_text(encoding="utf-8"))
    events = json.loads(artifacts.events_json.read_text(encoding="utf-8"))
    with artifacts.timeseries_csv.open(encoding="utf-8", newline="") as stream:
        full_rows = list(csv.DictReader(stream))
    with artifacts.plot_data_csv.open(encoding="utf-8", newline="") as stream:
        plot_rows = list(csv.DictReader(stream))

    assert configuration["fixed_parameters"]["observation_source"] == "IDEAL_BENCHMARK"
    assert configuration["metric_summary"]["full_rate_sample_count"] == len(full_rows)
    assert len(full_rows) > len(plot_rows)
    assert configuration["metric_summary"]["allocation_failure_count"] == sum(
        item["allocation"]["kind"] == "AllocationFailure"
        for item in events["actuators"]
    )
    assert configuration["metric_summary"]["motor_state_limiting_count"] == sum(
        item["motor_state_limited"] for item in events["plant"]
    )


def test_run_does_not_mutate_baseline_controller_configuration(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    controller_before = repr(params.control)
    simulation_before = repr(simulation_params)
    _run(
        tmp_path / "A-05",
        scenario=_scenario("A-05"),
        params=params,
        simulation_params=simulation_params,
    )
    assert repr(params.control) == controller_before
    assert repr(simulation_params) == simulation_before


def test_identical_seed_and_configuration_are_byte_reproducible(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    first = _run(
        tmp_path / "first",
        scenario=_scenario("H-WX"),
        params=params,
        simulation_params=simulation_params,
    )
    second = _run(
        tmp_path / "second",
        scenario=_scenario("H-WX"),
        params=params,
        simulation_params=simulation_params,
    )
    for first_path, second_path in (
        (first.configuration_json, second.configuration_json),
        (first.events_json, second.events_json),
        (first.timeseries_csv, second.timeseries_csv),
        (first.plot_data_csv, second.plot_data_csv),
    ):
        assert first_path.read_bytes() == second_path.read_bytes()
