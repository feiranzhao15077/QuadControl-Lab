"""Phase 6-2-a tests for the formal simulation clock."""

from __future__ import annotations

import math

import pytest

from simulation.clock import ClockError, SimulationClock, SimulationStep

pytestmark = pytest.mark.unit


def make_clock(**overrides: float) -> SimulationClock:
    values = {
        "dt_physics_s": 0.001,
        "dt_control_s": 0.01,
        "dt_sensor_s": 0.01,
        "duration_s": 0.1,
    }
    values.update(overrides)
    return SimulationClock(**values)


def collect_steps(clock: SimulationClock) -> tuple[SimulationStep, ...]:
    steps: list[SimulationStep] = []
    while not clock.finished:
        steps.append(clock.advance())
    return tuple(steps)


def test_clock_has_one_time_state_and_derives_time_from_the_step_index() -> None:
    clock = make_clock(duration_s=0.005)

    assert "_time_s" not in vars(clock)
    while not clock.finished:
        assert clock.time_s == clock.step_index * clock.dt_physics_s
        clock.advance()
    assert clock.time_s == clock.step_index * clock.dt_physics_s


def test_clock_reset_reproduces_the_same_steps_bit_for_bit() -> None:
    clock = make_clock(dt_physics_s=0.003, dt_control_s=0.009, dt_sensor_s=0.006, duration_s=0.03)

    first = collect_steps(clock)
    clock.reset()
    second = collect_steps(clock)

    assert first == second
    assert tuple(step.time_s.hex() for step in first) == tuple(step.time_s.hex() for step in second)


@pytest.mark.parametrize(
    "overrides",
    [
        {"dt_control_s": 0.0035},
        {"dt_sensor_s": 0.0025},
        {"duration_s": 0.1005},
    ],
)
def test_clock_rejects_non_integer_period_relationships(overrides: dict[str, float]) -> None:
    with pytest.raises(ClockError, match="integer multiple"):
        make_clock(**overrides)


@pytest.mark.parametrize("value", [0.0, -0.001, math.nan, math.inf, -math.inf])
@pytest.mark.parametrize(
    "field",
    ["dt_physics_s", "dt_control_s", "dt_sensor_s", "duration_s"],
)
def test_clock_rejects_non_positive_or_non_finite_inputs(field: str, value: float) -> None:
    with pytest.raises(ClockError, match=f"{field} must be positive and finite"):
        make_clock(**{field: value})


def test_clock_reports_start_of_step_and_refuses_to_advance_after_finish() -> None:
    clock = make_clock(duration_s=0.002)

    first = clock.advance()
    second = clock.advance()

    assert first == SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001)
    assert second == SimulationStep(step_index=1, time_s=0.001, dt_physics_s=0.001)
    assert clock.finished
    with pytest.raises(ClockError, match="clock is finished"):
        clock.advance()
