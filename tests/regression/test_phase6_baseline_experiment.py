"""Regression contracts for Phase 6-6-1 baseline artifact generation."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import pytest

from core.params import QuadParams, SimulationParams
from experiments.simulation.baseline import BaselineScenario, run_baseline_scenario

pytestmark = pytest.mark.regression

TEST_DURATION_S = 0.02
SIMULATION_HASH = "b" * 64
GIT_COMMIT = "phase6-baseline-test"


def _run(
    directory: Path,
    *,
    scenario: BaselineScenario,
    params: QuadParams,
    simulation_params: SimulationParams,
):
    return run_baseline_scenario(
        scenario=scenario,
        params=params,
        simulation_params=simulation_params,
        output_directory=directory,
        git_commit=GIT_COMMIT,
        simulation_params_sha256=SIMULATION_HASH,
        duration_s=TEST_DURATION_S,
    )


def test_hover_baseline_exports_required_state_control_actuator_and_sensor_fields(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    artifacts = _run(
        tmp_path / "hover",
        scenario=BaselineScenario.HOVER,
        params=params,
        simulation_params=simulation_params,
    )

    with artifacts.timeseries_csv.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == round(TEST_DURATION_S / simulation_params.dt_physics_s)
    required = {
        "position_x_world_m",
        "velocity_x_world_mps",
        "quaternion_w",
        "angular_velocity_x_body_radps",
        "reference_quaternion_w",
        "command_omega_x_body_radps",
        "rotor_0_command_radps2",
        "rotor_0_state_radps",
        "allocation_status",
        "observation_timestamp_s",
        "observation_source",
    }
    assert required <= set(rows[0])
    assert {row["observation_source"] for row in rows} == {"IDEAL_BENCHMARK"}
    assert artifacts.events_json.is_file()
    assert artifacts.plot_data_csv.is_file()


def test_attitude_step_configuration_records_nonzero_fixed_reference(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    artifacts = _run(
        tmp_path / "attitude_step",
        scenario=BaselineScenario.ATTITUDE_STEP,
        params=params,
        simulation_params=simulation_params,
    )

    configuration = json.loads(artifacts.configuration_json.read_text(encoding="utf-8"))
    assert configuration["scenario"] == "attitude_step"
    assert configuration["input"]["attitude_reference_q_wb"][1] > 0.0
    assert configuration["fixed_parameters"]["observation_source"] == "IDEAL_BENCHMARK"
    assert configuration["fixed_parameters"]["rotor_time_constant_s"] == 0.0
    assert "not a stability proof" in configuration["interpretation_limit"]


def test_baseline_artifacts_are_byte_reproducible(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    first = _run(
        tmp_path / "first",
        scenario=BaselineScenario.ATTITUDE_STEP,
        params=params,
        simulation_params=simulation_params,
    )
    second = _run(
        tmp_path / "second",
        scenario=BaselineScenario.ATTITUDE_STEP,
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


def test_event_log_keeps_observation_and_allocation_provenance(
    tmp_path: Path,
    params: QuadParams,
    simulation_params: SimulationParams,
) -> None:
    artifacts = _run(
        tmp_path / "hover",
        scenario=BaselineScenario.HOVER,
        params=params,
        simulation_params=simulation_params,
    )

    events = json.loads(artifacts.events_json.read_text(encoding="utf-8"))
    assert events["observations"][0]["source"] == "IDEAL_BENCHMARK"
    assert events["controls"][0]["reference_q_wb"] == [1.0, 0.0, 0.0, 0.0]
    assert events["actuators"][0]["allocation"]["kind"] == "AllocationResult"
    assert events["actuators"][0]["rotor_command_radps2"] is not None
