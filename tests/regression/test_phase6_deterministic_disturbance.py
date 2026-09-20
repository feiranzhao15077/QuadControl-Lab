"""Regression contracts for Phase 6-6-2b deterministic torque-pulse experiments."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from core.params import QuadParams, SimulationParams
from core.state import stationary_state
from experiments.simulation.deterministic_disturbance import (
    DISTURBANCE_SCENARIOS,
    PULSE_END_S,
    PULSE_START_S,
    PULSE_TORQUE_MAGNITUDE_NM,
    BodyTorquePulse,
    DisturbanceScenario,
    run_disturbance_scenario,
)
from experiments.simulation.metrics import (
    DISTURBANCE_BODY_RATE_TOLERANCE_RADPS,
    SETTLING_TOLERANCE_RAD,
    disturbance_recovery_time_s,
)

pytestmark = pytest.mark.regression

TEST_DURATION_S = 1.2
SIMULATION_HASH = "d" * 64
GIT_COMMIT = "phase6-deterministic-disturbance-test"


def _scenario(experiment_id: str) -> DisturbanceScenario:
    return next(item for item in DISTURBANCE_SCENARIOS if item.experiment_id == experiment_id)


def _run(
    directory: Path,
    *,
    scenario: DisturbanceScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
):
    return run_disturbance_scenario(
        scenario=scenario,
        params=params,
        simulation_params=simulation_params,
        output_directory=directory,
        git_commit=GIT_COMMIT,
        simulation_params_sha256=SIMULATION_HASH,
        duration_s=TEST_DURATION_S,
    )


def test_minimal_matrix_and_frozen_pulse_parameters() -> None:
    assert [item.experiment_id for item in DISTURBANCE_SCENARIOS] == [
        "T-00",
        "T-RP",
        "T-PP",
    ]
    assert PULSE_START_S == 1.0
    assert PULSE_END_S == 1.1
    assert PULSE_TORQUE_MAGNITUDE_NM == 0.05
    assert _scenario("T-RP").torque_body_Nm == (0.05, 0.0, 0.0)
    assert _scenario("T-PP").torque_body_Nm == (0.0, 0.05, 0.0)


def test_pulse_is_active_only_on_half_open_window_in_body_flu() -> None:
    pulse = BodyTorquePulse(torque_body_Nm=np.array([0.05, 0.0, 0.0]))
    state = stationary_state(altitude_m=1.0)
    np.testing.assert_array_equal(
        pulse.forces(state=state, time_s=PULSE_START_S - 0.001).torque_body_Nm,
        np.zeros(3),
    )
    np.testing.assert_array_equal(
        pulse.forces(state=state, time_s=PULSE_START_S).torque_body_Nm,
        [0.05, 0.0, 0.0],
    )
    np.testing.assert_array_equal(
        pulse.forces(state=state, time_s=PULSE_END_S - 0.001).torque_body_Nm,
        [0.05, 0.0, 0.0],
    )
    np.testing.assert_array_equal(
        pulse.forces(state=state, time_s=PULSE_END_S).torque_body_Nm,
        np.zeros(3),
    )


def test_environment_pulse_defensively_copies_and_does_not_modify_inputs() -> None:
    torque = np.array([0.05, 0.0, 0.0])
    state = stationary_state(altitude_m=1.0)
    state_before = state.as_vector()
    pulse = BodyTorquePulse(torque_body_Nm=torque)
    torque[0] = 99.0
    forces = pulse.forces(state=state, time_s=PULSE_START_S)

    np.testing.assert_array_equal(forces.torque_body_Nm, [0.05, 0.0, 0.0])
    np.testing.assert_array_equal(state.as_vector(), state_before)
    assert not forces.torque_body_Nm.flags.writeable


def test_recovery_starts_at_pulse_end_and_requires_both_conditions() -> None:
    recovery, not_recovered = disturbance_recovery_time_s(
        [1.0, 1.1, 1.2, 1.3],
        [2.0 * SETTLING_TOLERANCE_RAD, 0.0, 0.0, 0.0],
        [0.0, 2.0 * DISTURBANCE_BODY_RATE_TOLERANCE_RADPS, 0.0, 0.0],
        disturbance_end_s=1.1,
    )
    assert recovery == pytest.approx(0.1)
    assert not not_recovered


def test_recovery_accepts_float_roundoff_at_exact_pulse_end() -> None:
    recovery, not_recovered = disturbance_recovery_time_s(
        [1.0999999999999999, 1.101],
        [0.0, 0.0],
        [0.0, 0.0],
        disturbance_end_s=1.1,
    )
    assert recovery == 0.0
    assert not not_recovered


def test_unrecovered_window_returns_null_and_explicit_status() -> None:
    recovery, not_recovered = disturbance_recovery_time_s(
        [1.1, 1.2, 1.3],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 2.0 * DISTURBANCE_BODY_RATE_TOLERANCE_RADPS],
        disturbance_end_s=1.1,
    )
    assert recovery is None
    assert not_recovered


def test_run_preserves_reference_source_and_records_full_rate_evidence(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    artifacts = _run(
        tmp_path / "T-RP",
        scenario=_scenario("T-RP"),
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
    assert {item["source"] for item in events["observations"]} == {"IDEAL_BENCHMARK"}
    assert {tuple(item["reference_q_wb"]) for item in events["controls"]} == {
        (1.0, 0.0, 0.0, 0.0)
    }
    assert configuration["metric_summary"]["full_rate_sample_count"] == len(full_rows)
    assert len(full_rows) > len(plot_rows)
    assert events["disturbance"]["active_physics_step_count"] == 100
    assert configuration["metric_summary"]["allocation_failure_count"] == sum(
        item["allocation"]["kind"] == "AllocationFailure"
        for item in events["actuators"]
    )
    assert configuration["metric_summary"]["motor_state_limiting_count"] == sum(
        item["motor_state_limited"] for item in events["plant"]
    )


def test_run_does_not_mutate_baseline_gains_or_configuration(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    controller_before = repr(params.control)
    simulation_before = repr(simulation_params)
    _run(
        tmp_path / "T-PP",
        scenario=_scenario("T-PP"),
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
        scenario=_scenario("T-RP"),
        params=params,
        simulation_params=simulation_params,
    )
    second = _run(
        tmp_path / "second",
        scenario=_scenario("T-RP"),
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


def test_matrix_does_not_define_noise_fault_or_monte_carlo_cases() -> None:
    text = " ".join(
        f"{item.experiment_id} {item.scenario}" for item in DISTURBANCE_SCENARIOS
    ).lower()
    assert "noise" not in text
    assert "fault" not in text
    assert "monte" not in text
