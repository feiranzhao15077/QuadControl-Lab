"""Incremental scheduling and telemetry must preserve the existing formal plant path."""

from __future__ import annotations

import numpy as np
import pytest

from experiments.autonomy.live_benchmark import run_live_benchmark
from simulation.clock import SimulationClock
from simulation.integrator import RungeKutta4Integrator
from simulation.scheduler import SchedulerHooks, SimulationScheduler


def test_committed_iterator_cannot_be_used_to_advance_the_simulation_clock() -> None:
    clock = SimulationClock(dt_physics_s=.001, dt_control_s=.01, dt_sensor_s=.01, duration_s=.01)
    scheduler = SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator())
    state = np.zeros(13)
    state[6] = 1
    iterator = scheduler.iter_steps(
        initial_state=state,
        hooks=SchedulerHooks(on_dynamics=lambda _step, vector, _input: np.zeros_like(vector)),
    )
    first = next(iterator)
    assert first.step.step_index == 0
    assert clock.step_index == 1
    # A consumer may alter only its snapshot, not the integrator's held state.
    first.state.setflags(write=True)
    first.state[0] = 100
    second = next(iterator)
    assert second.state[0] == 0
    clock.advance()
    with pytest.raises(ValueError, match="committed-step consumer"):
        next(iterator)


def test_live_observer_does_not_change_fixed_step_plant_with_pause_or_disconnected_viewer() -> None:
    import time

    first = run_live_benchmark(on_sample=lambda _sample: None, duration_s=.2, attitude_step=True)
    samples = []

    def delayed(sample) -> None:
        samples.append(sample)
        if sample.state_index == 50:
            time.sleep(.005)  # Presentation pause, outside simulation arithmetic.

    second = run_live_benchmark(on_sample=delayed, duration_s=.2, attitude_step=True)
    np.testing.assert_array_equal(first, second)
    np.testing.assert_array_equal(second, np.array([
        (*s.position_enu_m, *s.velocity_enu_mps, *s.attitude_wxyz,
         *s.angular_velocity_flu_radps) for s in samples
    ]))
    assert samples[0].state_index == 1
    assert samples[0].sim_time_s == .001
    assert samples[-1].sim_time_s == .2
