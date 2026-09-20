"""The scheduler: the simulation loop and its callback contract (Phase 6-1).

WHAT THIS OWNS
--------------
The **order** in which the layers are consulted each physics step, and the decision of
which steps are control steps and which are sensor steps. That is all. Every computation
belongs to a layer, and every layer is reached through a callback, so this module can be
tested with trivial stand-ins and cannot accidentally grow a physics model.

WHY CALLBACKS RATHER THAN DIRECT IMPORTS
----------------------------------------
The runner supplies the controller and the sensor as callables. Two reasons:

1. **The controller must not be imported by name here.** The scheduler *calls* the control
   layer, and the control layer must not depend on the scheduler (rules A1/A2). Routing the
   call through an injected callable keeps that direction visible in the code rather than
   merely intended in a document - the same lesson Phase 5 drew when it found a controller
   importing the parameter loader.
2. **This phase wires no real control.** Phase 6-1 delivers the framework; a caller can
   exercise the loop with a stub before any real dynamics exists.

THE STEP ORDER, AND WHY IT IS THIS ORDER
----------------------------------------
For each physics step the scheduler performs:

    1. sensor callback   - sample the state that is already available
    2. controller callback - decide using the most recent sample
    3. dynamics callback - evaluate the derivative under that decision
    4. integrator        - advance the state

Two properties follow, and both are load-bearing:

* **Causality.** A decision may only use information available *before* it. The controller
  is invoked after the sample and before the state advances, so it cannot see the future
  state; the one-step feedback delay of AC-22 survives.
* **Zero-order hold.** The command produced at step ``k`` is the command integrated at step
  ``k``; commands do not change mid-substep (AC-24), because the integrator consumes the
  derivative the dynamics callback computed from that command.

NO WALL CLOCK
-------------
Time comes only from :class:`~simulation.clock.SimulationClock`. This module never reads a
host clock, and the ``forbid_wall_clock`` policy in ``simulation_params.yaml`` makes that a
platform rule rather than a preference.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from simulation.clock import SimulationClock, SimulationStep
from simulation.integrator.model import IntegratorProtocol

__all__ = [
    "ControlCallback",
    "DynamicsCallback",
    "SchedulerHooks",
    "SensorCallback",
    "SimulationScheduler",
]

#: Called on control steps. Receives the step and the latest sensor payload, and returns
#: whatever the caller wants carried forward (in Phase 6-1: a rotor command, unwired).
ControlCallback = Callable[[SimulationStep, object | None], object]

#: Called on sensor steps. Receives the step and returns a measurement payload.
SensorCallback = Callable[[SimulationStep], object]

#: Called every physics step to produce the state derivative under the current command.
DynamicsCallback = Callable[[SimulationStep, object | None], np.ndarray]


@dataclass(frozen=True, slots=True)
class SchedulerHooks:
    """The callbacks a run is assembled from.

    ``on_dynamics`` is required because a run without dynamics is not a simulation. The
    sensor and control callbacks are optional so that the loop can be exercised before
    either exists - and so that a test can assert the *ordering* they impose without
    standing up a controller.
    """

    on_dynamics: DynamicsCallback
    on_sensor: SensorCallback | None = None
    on_control: ControlCallback | None = None


@dataclass(frozen=True, slots=True)
class StepOutcome:
    """What one completed physics step produced; the raw material of a log row.

    ``state`` is the state **after** the step, so the trajectory is recoverable from the
    outcomes alone. Recording it here rather than recomputing it in the runner means there
    is exactly one integration per step: a second computation could disagree with the first
    if an integrator were non-deterministic, and the log is what results get cited from.
    """

    step: SimulationStep
    state: np.ndarray
    sampled: bool
    controlled: bool
    quaternion_norm_error_before: float
    quaternion_norm_error_after: float

    def __post_init__(self) -> None:
        frozen = np.array(np.asarray(self.state, dtype=float), dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "state", frozen)


class SimulationScheduler:
    """Drives one simulation run: N physics steps with the three layers in fixed order.

    The scheduler holds **no state of its own** beyond the clock and the current command.
    Everything else belongs to the layers it calls, which is what keeps "who owns the
    rotor speed" and "who owns the integral" answerable from the module boundaries alone.
    """

    def __init__(self, *, clock: SimulationClock, integrator: IntegratorProtocol) -> None:
        self._clock = clock
        self._integrator = integrator

    # ------------------------------------------------------------------ access
    @property
    def clock(self) -> SimulationClock:
        """The run's only time source. Exposed read-only."""
        return self._clock

    @property
    def integrator(self) -> IntegratorProtocol:
        return self._integrator

    # --------------------------------------------------------------------- run
    def run(self, *, initial_state: np.ndarray, hooks: SchedulerHooks) -> tuple[StepOutcome, ...]:
        """Run to the clock's configured duration and return one outcome per physics step.

        ``initial_state`` is the 13-dimensional state vector (C-5); it is copied, so the
        caller's array is never mutated. The loop is a pure function of its inputs: same
        clock, same callbacks and same seed give the same outcomes, step for step.
        """
        clock = self._clock
        if clock.step_index != 0:
            raise ValueError(
                "the scheduler requires a fresh clock; reuse would continue an earlier run "
                "and make the recorded time series ambiguous"
            )

        state = np.array(np.asarray(initial_state, dtype=float), dtype=float, copy=True)
        outcomes: list[StepOutcome] = []
        payload: object | None = None
        command: object | None = None

        while not clock.finished:
            step = clock.current_step()

            # 1. sensor: sample what is already available
            sampled = False
            if hooks.on_sensor is not None and clock.is_sensor_step():
                payload = hooks.on_sensor(step)
                sampled = True

            # 2. control: decide from the most recent sample, never from the future state
            controlled = False
            if hooks.on_control is not None and clock.is_control_step():
                command = hooks.on_control(step, payload)
                controlled = True

            # 3. dynamics: the derivative under the current command, then
            # 4. integrate: advance the state.
            #
            # The derivative is bound through a named closure rather than a lambda with
            # default arguments: the integrator calls it with the state under test (for a
            # multi-stage method that is an intermediate state, not the current one), so it
            # must ignore that argument and evaluate the frozen derivative for this step.
            current_step = step
            current_command = command
            current_hooks = hooks

            def derivative(
                state_under_test: np.ndarray,
                *,
                _step: SimulationStep = current_step,
                _command: object | None = current_command,
                _hooks: SchedulerHooks = current_hooks,
            ) -> np.ndarray:
                del state_under_test  # the dynamics callback owns the state it evaluates
                return _hooks.on_dynamics(_step, _command)

            result = self._integrator.step(
                derivative=derivative, state=state, dt_s=clock.dt_physics_s
            )
            state = np.array(result.state, dtype=float)

            completed = clock.advance()
            outcomes.append(
                StepOutcome(
                    step=completed,
                    state=state,
                    sampled=sampled,
                    controlled=controlled,
                    quaternion_norm_error_before=result.quaternion_norm_error_before,
                    quaternion_norm_error_after=result.quaternion_norm_error_after,
                )
            )

        return tuple(outcomes)
