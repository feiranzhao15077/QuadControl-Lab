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
    3. plant-input callback - advance discrete plant state exactly once
    4. dynamics callback - evaluate each stage under the held plant input
    5. integrator        - advance the state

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

from collections.abc import Callable, Iterator
from dataclasses import dataclass, field

import numpy as np

from simulation.clock import SimulationClock, SimulationStep
from simulation.integrator.model import IntegratorProtocol

__all__ = [
    "CommittedState",
    "ControlCallback",
    "DynamicsCallback",
    "PlantInputCallback",
    "SchedulerHooks",
    "SensorCallback",
    "SensorContextCallback",
    "SimulationScheduler",
]

#: Called once on control boundaries. Receives the step and latest held sensor payload,
#: and returns the command to hold until a later control boundary.
ControlCallback = Callable[[SimulationStep, object | None], object]

#: Called once on sensor boundaries. The state is the committed ``x_k`` at the start of
#: the physics step, never an RK4 stage state or the future ``x_{k+1}``.
SensorCallback = Callable[[SimulationStep, np.ndarray], object]

#: Called exactly once per physics step after any scheduled control update. This is the
#: boundary for discrete actuator state advance. Its returned plant input is frozen by
#: convention for all integrator stages in that physics step.
PlantInputCallback = Callable[[SimulationStep, np.ndarray, object | None], object]

#: Called by the integrator for each stage. It must be a side-effect-free evaluation of
#: ``f(state_under_test, held_command)``: discrete motor, sensor, controller, clock and
#: logging state may not advance inside this callback.
DynamicsCallback = Callable[[SimulationStep, np.ndarray, object | None], np.ndarray]

_COMMITTED_STATE_ORIGIN = object()


@dataclass(frozen=True, slots=True)
class CommittedState:
    """A state snapshot issued only at a scheduler commit boundary.

    This token distinguishes the formal sensor input from an arbitrary RK4 stage
    vector. The array is backed by immutable bytes and cannot be reopened for writes.
    """

    step_index: int
    vector: np.ndarray
    _origin: object = field(repr=False, compare=False)

    def __post_init__(self) -> None:
        if self._origin is not _COMMITTED_STATE_ORIGIN:
            raise ValueError("committed state must originate from the scheduler")
        if type(self.step_index) is not int or self.step_index < 0:
            raise ValueError("committed state step must be a non-negative int")
        vector = np.asarray(self.vector, dtype=float)
        if vector.shape != (13,) or not np.all(np.isfinite(vector)):
            raise ValueError("committed state must be a finite 13-vector")
        object.__setattr__(
            self, "vector", np.frombuffer(vector.tobytes(), dtype=float)
        )


#: Optional formal-sensor boundary. The second argument proves scheduler commit
#: provenance; the third is the preceding held input, never the current control output.
SensorContextCallback = Callable[[SimulationStep, CommittedState, object], object]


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
    on_sensor_context: SensorContextCallback | None = None
    on_control: ControlCallback | None = None
    on_plant_input: PlantInputCallback | None = None

    def __post_init__(self) -> None:
        if self.on_sensor is not None and self.on_sensor_context is not None:
            raise ValueError("choose only one sensor callback path")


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
    def run(
        self,
        *,
        initial_state: np.ndarray,
        hooks: SchedulerHooks,
        initial_plant_input: object | None = None,
    ) -> tuple[StepOutcome, ...]:
        """Collect the same committed steps exposed by :meth:`iter_steps`."""
        return tuple(self.iter_steps(
            initial_state=initial_state,
            hooks=hooks,
            initial_plant_input=initial_plant_input,
        ))

    def iter_steps(
        self,
        *,
        initial_state: np.ndarray,
        hooks: SchedulerHooks,
        initial_plant_input: object | None = None,
    ) -> Iterator[StepOutcome]:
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
        payload: object | None = None
        command: object | None = None
        previous_plant_input = initial_plant_input

        if hooks.on_sensor_context is not None and previous_plant_input is None:
            raise ValueError("context sensor requires an explicit initial plant input")

        while not clock.finished:
            step = clock.current_step()
            expected_clock_index = step.step_index

            # 1. sensor: sample the committed x_k exactly once on its discrete boundary.
            # A read-only copy prevents an observer from mutating the state that is about
            # to be integrated.
            sampled = False
            has_sensor = hooks.on_sensor is not None or hooks.on_sensor_context is not None
            if has_sensor and clock.is_sensor_step():
                sensor_state = np.array(state, dtype=float, copy=True)
                sensor_state.setflags(write=False)
                if hooks.on_sensor_context is not None:
                    if previous_plant_input is None:
                        raise ValueError(
                            "context sensor requires the previous held plant input"
                        )
                    committed = CommittedState(
                        step_index=step.step_index,
                        vector=sensor_state,
                        _origin=_COMMITTED_STATE_ORIGIN,
                    )
                    payload = hooks.on_sensor_context(
                        step, committed, previous_plant_input
                    )
                elif hooks.on_sensor is not None:
                    payload = hooks.on_sensor(step, sensor_state)
                self._require_clock_unchanged(
                    expected_clock_index, callback_name="sensor callback"
                )
                sampled = True

            # 2. control: decide once from the latest held sample. The returned object is
            # held unchanged across every RK stage and subsequent physics substeps until
            # the next control boundary. Dynamics callbacks must treat it as read-only.
            controlled = False
            if hooks.on_control is not None and clock.is_control_step():
                command = hooks.on_control(step, payload)
                self._require_clock_unchanged(
                    expected_clock_index, callback_name="control callback"
                )
                controlled = True

            # 3. Advance discrete plant state exactly once and freeze its output for the
            # complete numerical integration step. With no callback, the held command is
            # the plant input, preserving the Phase 6-5-b generic callback behaviour.
            plant_input = command
            if hooks.on_plant_input is not None:
                plant_state = np.array(state, dtype=float, copy=True)
                plant_state.setflags(write=False)
                plant_input = hooks.on_plant_input(step, plant_state, command)
                self._require_clock_unchanged(
                    expected_clock_index, callback_name="plant-input callback"
                )

            # 4. dynamics: evaluate every stage under the frozen plant input, then
            # 5. integrate and commit the next state.
            #
            # The derivative closure freezes only the discrete step and held command. It
            # deliberately forwards ``state_under_test``: RK4 k1/k2/k3/k4 must evaluate
            # the dynamics at their own stage states rather than at x_k four times.
            current_step = step
            current_plant_input = plant_input
            current_hooks = hooks

            def derivative(
                state_under_test: np.ndarray,
                *,
                _step: SimulationStep = current_step,
                _plant_input: object | None = current_plant_input,
                _hooks: SchedulerHooks = current_hooks,
                _expected_clock_index: int = expected_clock_index,
            ) -> np.ndarray:
                evaluated = _hooks.on_dynamics(_step, state_under_test, _plant_input)
                self._require_clock_unchanged(
                    _expected_clock_index, callback_name="dynamics callback"
                )
                return evaluated

            result = self._integrator.step(
                derivative=derivative, state=state, dt_s=clock.dt_physics_s
            )
            state = np.array(result.state, dtype=float)
            previous_plant_input = plant_input

            completed = clock.advance()
            yield StepOutcome(
                    step=completed,
                    state=state,
                    sampled=sampled,
                    controlled=controlled,
                    quaternion_norm_error_before=result.quaternion_norm_error_before,
                    quaternion_norm_error_after=result.quaternion_norm_error_after,
            )
            # Consumers may pause outside numerical work, but never own the clock.
            self._require_clock_unchanged(
                expected_clock_index + 1, callback_name="committed-step consumer"
            )

    def _require_clock_unchanged(self, expected_index: int, *, callback_name: str) -> None:
        """Reject callbacks that advance the only simulation clock.

        A derivative may be evaluated several times by one integrator step. Allowing any
        callback to advance the clock would make one physics step consume several times,
        so clock advancement remains the scheduler's operation after state commit.
        """
        actual_index = self._clock.step_index
        if actual_index != expected_index:
            raise ValueError(
                f"{callback_name} advanced SimulationClock from step {expected_index} "
                f"to {actual_index}; callbacks may not own simulation time"
            )
