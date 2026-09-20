"""First assembly evidence for the ESTIMATED attitude inner-loop path."""

from __future__ import annotations

import numpy as np
import pytest

from core.contracts import ObservationSource
from core.state import stationary_state
from experiments.simulation.observation_inner_loop import AttitudeInnerLoopObservationPath
from tests.unit.test_observation_inner_loop import _controller

pytestmark = pytest.mark.regression

DT_CONTROL_S = 0.01


def _build_path(params, source: ObservationSource, seed: int) -> AttitudeInnerLoopObservationPath:
    from controllers.reference import AttitudeReference
    from core.state import quaternion_from_euler_zyx

    return AttitudeInnerLoopObservationPath(
        source=source,
        controller=_controller(params),
        attitude_reference=AttitudeReference(
            q_ref_wb=quaternion_from_euler_zyx(0.0, 0.0, 0.0)
        ),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        dt_control_s=DT_CONTROL_S,
        random_seed=seed,
    )


def test_estimated_observation_reaches_existing_inner_loop_without_controller_changes(
    params,
) -> None:
    path = _build_path(params, ObservationSource.ESTIMATED, seed=11)
    truth = stationary_state(altitude_m=1.0)

    traces = [
        path.step(state=truth, time_s=index * DT_CONTROL_S)
        for index in range(3)
    ]

    assert all(trace.adapted.accepted for trace in traces)
    assert all(
        trace.observation.source is ObservationSource.ESTIMATED for trace in traces
    )
    assert all(trace.adapted.state_view is not None for trace in traces)
    assert all(
        trace.adapted.state_view is not None
        and trace.adapted.state_view.state is not truth
        for trace in traces
    )
    assert [trace.observation.timestamp for trace in traces] == [0.0, 0.01, 0.02]
    assert all(trace.control_step.step_index == index for index, trace in enumerate(traces))


def test_ideal_benchmark_remains_a_separate_explicit_path(params) -> None:
    estimated = _build_path(params, ObservationSource.ESTIMATED, seed=7)
    benchmark = _build_path(params, ObservationSource.IDEAL_BENCHMARK, seed=7)
    truth = stationary_state(altitude_m=1.0)

    estimated_trace = estimated.step(state=truth, time_s=0.0)
    benchmark_trace = benchmark.step(state=truth, time_s=0.0)

    assert estimated.source is ObservationSource.ESTIMATED
    assert benchmark.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated_trace.observation.source is ObservationSource.ESTIMATED
    assert benchmark_trace.observation.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated_trace.observation.validity is False
    assert benchmark_trace.observation.validity is True
    assert estimated_trace.adapted.field_validity.is_complete is False
    assert benchmark_trace.adapted.field_validity.is_complete is True


def test_same_seed_reproduces_observation_and_inner_loop_outputs(params) -> None:
    def run() -> list[tuple[np.ndarray, np.ndarray]]:
        path = _build_path(params, ObservationSource.ESTIMATED, seed=31)
        truth = stationary_state(altitude_m=1.0)
        return [
            (
                trace.observation.state.as_vector(),
                trace.control_step.wrench.as_vector(),
            )
            for trace in (
                path.step(state=truth, time_s=index * DT_CONTROL_S)
                for index in range(4)
            )
        ]

    first = run()
    second = run()
    for (first_state, first_wrench), (second_state, second_wrench) in zip(
        first,
        second,
        strict=True,
    ):
        np.testing.assert_array_equal(first_state, second_state)
        np.testing.assert_array_equal(first_wrench, second_wrench)
