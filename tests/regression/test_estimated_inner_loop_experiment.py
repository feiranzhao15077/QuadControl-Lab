"""Regression checks for the minimal source comparison experiment."""

from __future__ import annotations

import numpy as np
import pytest

from core.contracts import FieldValidity, ObservationSource
from experiments.simulation.estimated_inner_loop import run_attitude_inner_loop_hold

pytestmark = pytest.mark.regression


def test_experiment_compares_explicit_sources_without_integrating_state(params) -> None:
    estimated = run_attitude_inner_loop_hold(
        params=params,
        source=ObservationSource.ESTIMATED,
        seed=41,
        steps=4,
    )
    benchmark = run_attitude_inner_loop_hold(
        params=params,
        source=ObservationSource.IDEAL_BENCHMARK,
        seed=41,
        steps=4,
    )

    assert estimated.source is ObservationSource.ESTIMATED
    assert benchmark.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated.state_was_integrated is False
    assert benchmark.state_was_integrated is False
    assert estimated.metrics["observation_source"] == "ESTIMATED"
    assert benchmark.metrics["observation_source"] == "IDEAL_BENCHMARK"
    assert all(
        sample.field_validity.position is FieldValidity.INVALID
        and sample.field_validity.velocity is FieldValidity.INVALID
        and sample.field_validity.attitude is FieldValidity.VALID
        and sample.field_validity.angular_velocity is FieldValidity.VALID
        for sample in estimated.samples
    )
    assert all(sample.field_validity.is_complete for sample in benchmark.samples)
    assert estimated.metrics["timestamps_strictly_increasing"] is True
    assert benchmark.metrics["timestamps_strictly_increasing"] is True
    assert estimated.metrics["allocation_failure_count"] == 0
    assert benchmark.metrics["allocation_failure_count"] == 0
    assert estimated.metrics["motor_state_limiting_count"] == 0
    assert benchmark.metrics["motor_state_limiting_count"] == 0


def test_experiment_same_seed_is_bitwise_reproducible(params) -> None:
    first = run_attitude_inner_loop_hold(
        params=params,
        source=ObservationSource.ESTIMATED,
        seed=43,
        steps=5,
    )
    second = run_attitude_inner_loop_hold(
        params=params,
        source=ObservationSource.ESTIMATED,
        seed=43,
        steps=5,
    )

    assert first.metrics == second.metrics
    for left, right in zip(first.samples, second.samples, strict=True):
        assert left == right
        np.testing.assert_array_equal(
            np.asarray(left.rotor_command_squared_radps2),
            np.asarray(right.rotor_command_squared_radps2),
        )


def test_experiment_does_not_report_stability_or_robustness_claims(params) -> None:
    result = run_attitude_inner_loop_hold(
        params=params,
        source=ObservationSource.ESTIMATED,
        steps=2,
    )

    assert result.metrics["performance_claim"] is None
    assert result.metrics["state_was_integrated"] is False
