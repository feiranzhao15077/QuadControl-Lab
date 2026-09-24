"""Short in-memory paired execution checks; no performance comparison or artifacts."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ImuMeasurement, ObservationSource
from core.params import QuadParams, SimulationParams
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    build_paired_experiments,
)
from experiments.simulation.paired_run_descriptor import build_pair_descriptors
from experiments.simulation.paired_runner import PairedRunFailure, PairedRunner

pytestmark = pytest.mark.physics


def _short_pair(params: QuadParams, simulation_params: SimulationParams) -> PairedRunner:
    short_params = replace(
        simulation_params,
        baseline_id="phase3-short-execution-check",
        duration_s=20 * simulation_params.dt_physics_s,
    )
    config = PairedExperimentConfig(params, short_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    ideal_descriptor, estimated_descriptor = build_pair_descriptors(ideal, estimated)
    return PairedRunner(
        ideal=ideal,
        estimated=estimated,
        ideal_descriptor=ideal_descriptor,
        estimated_descriptor=estimated_descriptor,
    )


def test_short_pair_consumes_each_declared_source_and_advances_both_plants(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    pair = _short_pair(params, simulation_params)
    result = pair.run()
    assert len(result.ideal.truth) == len(result.estimated.truth) == 20
    assert len(result.ideal.controls) == len(result.estimated.controls) == 2
    for log, source in (
        (result.ideal, ObservationSource.IDEAL_BENCHMARK),
        (result.estimated, ObservationSource.ESTIMATED),
    ):
        assert log.meta.source is source
        assert len(log.observations) == len(log.controls)
        assert all(row.source is source for row in log.observations)
        assert all(np.isfinite(row.true_attitude).all() for row in log.truth)
        assert log.truth[-1].state_index == 20
        assert log.audit.fallback_count == 0
        assert log.audit.failure_event is None
    assert result.ideal.meta.config_hash == result.estimated.meta.config_hash
    assert result.ideal.meta.code_tree_sha256 == result.estimated.meta.code_tree_sha256


def test_estimated_sensor_rejection_keeps_step_and_never_falls_back(
    params: QuadParams,
    simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pair = _short_pair(params, simulation_params)
    sensor = pair._estimated.runner._sensor

    def invalid_measurement(*, state, time_s, acceleration_world_mps2):
        return ImuMeasurement(
            time_s=time_s,
            angular_velocity_body_radps=np.zeros(3),
            specific_force_body_mps2=np.zeros(3),
        )

    monkeypatch.setattr(sensor, "sample", invalid_measurement)
    with pytest.raises(PairedRunFailure) as caught:
        pair.run()
    failure = caught.value
    assert failure.completed_ideal is not None
    assert failure.audit.rejected_observation_count == 1
    assert failure.audit.fallback_count == 0
    assert failure.audit.failure_event is not None
    assert failure.audit.failure_event.arm is ObservationSource.ESTIMATED
    assert failure.audit.failure_event.stage == "sensor"
    assert failure.audit.failure_event.step_index == 0
    assert failure.audit.failure_event.sample_index == 0
    assert failure.audit.failure_event.timestamp == 0.0


def test_short_pair_replays_with_the_same_fixed_configuration(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    first = _short_pair(params, simulation_params).run()
    replay = _short_pair(params, simulation_params).run()
    for left, right in ((first.ideal, replay.ideal), (first.estimated, replay.estimated)):
        assert left.meta == right.meta
        assert left.observations == right.observations
        assert left.truth == right.truth
        for left_control, right_control in zip(left.controls, right.controls, strict=True):
            np.testing.assert_array_equal(
                left_control.actuator_command.rotor_speed_squared_radps2,
                right_control.actuator_command.rotor_speed_squared_radps2,
            )
