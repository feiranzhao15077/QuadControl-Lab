"""The simulation runner: assemble the layers, drive the loop, return a log (Phase 6-1).

WHAT THIS OWNS
--------------
Assembly and the result object - nothing else. It constructs a clock, takes an already
constructed integrator, builds the scheduler, runs it, and packages the outcomes into a
:class:`SimulationLog`. It performs no physics and no control, so there is no arithmetic
here that could drift out of agreement with the layers it wires together.

WHAT IT DELIBERATELY DOES NOT DO YET
------------------------------------
It does not build the motor, sensor or dynamics layers, and it does not reach for a
controller. Those constructions belong to the phase that implements them; wiring them now
would mean the runner could not be tested without them, and would tempt this module into
becoming the place where policy about layer construction is decided. It accepts
:class:`~simulation.scheduler.model.SchedulerHooks` and runs them.

PROVENANCE
----------
Every run records the two configuration hashes and the git commit when they are supplied,
because ``parameter_management.md`` SEP-3 makes that the minimum for a reproducible result.
They are optional here so the skeleton is testable without a repository, but a run that
omits them is marked as such in the log rather than silently appearing complete.

NO WALL CLOCK
-------------
Neither this module nor anything below it reads a host clock. ``SimulationLog.time_s``
comes from the scheduler's ``SimulationStep`` values, which come from the clock.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass, field

import numpy as np

from simulation.clock import SimulationClock
from simulation.integrator.model import STATE_DIMENSION, IntegratorProtocol
from simulation.scheduler.model import SchedulerHooks, SimulationScheduler, StepOutcome

__all__ = ["SimulationLog", "SimulationRunner", "SimulationSpec"]


@dataclass(frozen=True, slots=True)
class SimulationSpec:
    """The numerical configuration of one run.

    Mirrors the timing fields of ``SimulationParams`` without depending on it: the runner
    takes plain numbers so that a test can run a scenario that is not in any file, which is
    the same injectability rule the controllers follow (A6/A7).
    """

    dt_physics_s: float
    dt_control_s: float
    dt_sensor_s: float
    duration_s: float

    def __post_init__(self) -> None:
        for name in ("dt_physics_s", "dt_control_s", "dt_sensor_s", "duration_s"):
            value = float(getattr(self, name))
            if not np.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite, got {value!r}")
            object.__setattr__(self, name, value)


@dataclass(frozen=True, slots=True)
class SimulationLog:
    """The recorded outcome of one run.

    Stores the per-step outcomes and the final state, plus whatever provenance the caller
    supplied. ``to_rows`` flattens to scalars for a Phase 6 logging baseline - explicitly a
    baseline and **not** a frozen schema (D-054②), so a later change to the field set is an
    ADR matter rather than a compatibility break.
    """

    outcomes: tuple[StepOutcome, ...]
    final_state: np.ndarray
    quad_params_sha256: str | None = None
    simulation_params_sha256: str | None = None
    git_commit: str | None = None
    metadata: tuple[tuple[str, str], ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        frozen = np.array(np.asarray(self.final_state, dtype=float), dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "final_state", frozen)

    def __len__(self) -> int:
        return len(self.outcomes)

    @property
    def steps(self) -> int:
        """Number of physics steps recorded."""
        return len(self.outcomes)

    @property
    def time_s(self) -> np.ndarray:
        """Simulated timestamps, taken from the clock - never from a host clock."""
        return np.array([o.step.time_s for o in self.outcomes], dtype=float)

    @property
    def is_time_monotonic(self) -> bool:
        """Whether the recorded times strictly increase, one physics period apart."""
        times = self.time_s
        if times.size < 2:
            return True
        deltas = np.diff(times)
        period = self.outcomes[0].step.dt_physics_s
        return bool(np.all(deltas > 0.0) and np.allclose(deltas, period, rtol=1e-12, atol=0.0))

    @property
    def max_quaternion_norm_error_before(self) -> float:
        """Worst pre-renormalisation drift, the quantity M-06 exists to expose."""
        if not self.outcomes:
            return 0.0
        return max(o.quaternion_norm_error_before for o in self.outcomes)

    @property
    def provenance_complete(self) -> bool:
        """Whether every SEP-3 field was supplied. A run without them is not reproducible."""
        return all(
            value is not None
            for value in (
                self.quad_params_sha256,
                self.simulation_params_sha256,
                self.git_commit,
            )
        )

    def to_rows(self) -> tuple[dict[str, float | int | bool], ...]:
        """Flatten to scalar rows. A Phase 6 logging baseline, not a frozen schema."""
        rows: list[dict[str, float | int | bool]] = []
        for outcome in self.outcomes:
            rows.append(
                {
                    "step_index": outcome.step.step_index,
                    "time_s": outcome.step.time_s,
                    "dt_physics_s": outcome.step.dt_physics_s,
                    "sampled": outcome.sampled,
                    "controlled": outcome.controlled,
                    "quaternion_norm_error_before": outcome.quaternion_norm_error_before,
                    "quaternion_norm_error_after": outcome.quaternion_norm_error_after,
                }
            )
        return tuple(rows)


class SimulationRunner:
    """Runs one simulation from an initial state and a set of hooks."""

    def __init__(
        self,
        *,
        integrator: IntegratorProtocol,
        on_commit: Callable[[StepOutcome], None] | None = None,
    ) -> None:
        self._integrator = integrator
        self._on_commit = on_commit

    def iter_steps(
        self,
        *,
        spec: SimulationSpec,
        initial_state: np.ndarray,
        hooks: SchedulerHooks,
        initial_plant_input: object | None = None,
    ) -> Iterator[StepOutcome]:
        """Yield committed states; caller pacing cannot change fixed simulation steps."""
        state = np.asarray(initial_state, dtype=float).reshape(-1)
        if state.shape != (STATE_DIMENSION,):
            raise ValueError(f"initial_state must have {STATE_DIMENSION} components (C-5)")
        clock = SimulationClock(
            dt_physics_s=spec.dt_physics_s,
            dt_control_s=spec.dt_control_s,
            dt_sensor_s=spec.dt_sensor_s,
            duration_s=spec.duration_s,
        )
        scheduler = SimulationScheduler(clock=clock, integrator=self._integrator)
        for outcome in scheduler.iter_steps(
            initial_state=state, hooks=hooks, initial_plant_input=initial_plant_input
        ):
            if self._on_commit is not None:
                self._on_commit(outcome)
            yield outcome

    def run(
        self,
        *,
        spec: SimulationSpec,
        initial_state: np.ndarray,
        hooks: SchedulerHooks,
        initial_plant_input: object | None = None,
        quad_params_sha256: str | None = None,
        simulation_params_sha256: str | None = None,
        git_commit: str | None = None,
        metadata: tuple[tuple[str, str], ...] = (),
    ) -> SimulationLog:
        """Run the configured duration and return the log.

        A fresh clock is constructed per call, so two runs of the same spec cannot inherit
        each other's time - the same reason the scheduler refuses a clock that has already
        advanced.
        """
        state = np.asarray(initial_state, dtype=float).reshape(-1)
        if state.shape != (STATE_DIMENSION,):
            raise ValueError(
                f"initial_state must have {STATE_DIMENSION} components (C-5), "
                f"got shape {state.shape}"
            )

        outcomes = tuple(self.iter_steps(
            spec=spec, initial_state=state, hooks=hooks,
            initial_plant_input=initial_plant_input,
        ))

        # The final state is the last recorded outcome, not a second integration: exactly
        # one advance per step keeps the log and the trajectory the same object.
        final_state = (
            outcomes[-1].state if outcomes else np.array(initial_state, dtype=float, copy=True)
        )
        return SimulationLog(
            outcomes=outcomes,
            final_state=final_state,
            quad_params_sha256=quad_params_sha256,
            simulation_params_sha256=simulation_params_sha256,
            git_commit=git_commit,
            metadata=metadata,
        )
