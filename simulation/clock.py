"""The simulation clock: the single source of simulated time (Phase 6-1).

WHY THIS EXISTS
---------------
``configs/simulation_params.yaml`` sets ``forbid_wall_clock: true``: simulated time is
``step_index * dt_physics_s`` and **no module may read the wall clock**. A rule like that
is only enforceable if time is owned by exactly one object, so this clock is that object.
Nothing else in ``simulation/`` computes a timestamp, and the scheduler takes every
timestamp from here.

DETERMINISM
-----------
The clock is a pure function of its construction arguments plus the number of advances.
It holds no RNG, reads no environment, and observes no clock of the host system. Two runs
constructed identically therefore produce bit-identical timestamps - which is what makes
a recorded result reproducible at all (SEP-3).

The periods are also validated here rather than assumed: a physics period that does not
divide the slower periods would silently change which cycle acts on stale data, so it is
rejected loudly at construction. That mirrors the discipline
``ControllerPipeline._check_dt`` already uses for the control period (D-052 / D-035) -
this module reuses the idea, not the code.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

__all__ = ["SimulationClock", "SimulationStep"]

#: Relative tolerance for the period-ratio checks. These compare exact design quantities,
#: so anything beyond floating-point round-off means a genuinely different number was
#: supplied.
_RATIO_TOLERANCE = 1e-9


class ClockError(ValueError):
    """A timing configuration that cannot be run (a contract violation, not a physics one)."""


@dataclass(frozen=True, slots=True)
class SimulationStep:
    """One physics step: the smallest unit of simulated time.

    ``time_s`` is the time **at the start** of the step, so a run of ``n`` steps covers
    ``[0, n * dt)``. Keeping the interval half-open avoids the classic ambiguity of
    whether the final sample is included, and makes "the time at which this state was
    produced" a single well-defined number rather than a range.
    """

    step_index: int
    time_s: float
    dt_physics_s: float


class SimulationClock:
    """Owns the physics step index and the simulated time derived from it.

    Immutable in its configuration, mutable only by :meth:`advance`. The index is
    deliberately **not** resettable: it indexes a log, and rewinding it would let two
    different steps share an index (the same reasoning the outer loop applies to its own
    step counter).
    """

    def __init__(
        self,
        *,
        dt_physics_s: float,
        dt_control_s: float,
        dt_sensor_s: float,
        duration_s: float,
    ) -> None:
        for name, value in (
            ("dt_physics_s", dt_physics_s),
            ("dt_control_s", dt_control_s),
            ("dt_sensor_s", dt_sensor_s),
            ("duration_s", duration_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ClockError(f"{name} must be positive and finite, got {value!r}")

        self._dt_physics = float(dt_physics_s)
        self._dt_control = float(dt_control_s)
        self._dt_sensor = float(dt_sensor_s)
        self._duration = float(duration_s)

        # Periods must nest exactly; see the module docstring for why this is checked
        # rather than assumed. ``dt_control_s`` is derived from control_rate_hz (D-035),
        # so it is the more meaningful half of the comparison.
        self._control_every = self._require_integer_multiple(
            self._dt_control, self._dt_physics, "dt_control_s", "dt_physics_s"
        )
        self._sensor_every = self._require_integer_multiple(
            self._dt_sensor, self._dt_physics, "dt_sensor_s", "dt_physics_s"
        )

        self._total_steps = round(self._duration / self._dt_physics)
        if self._total_steps < 1:
            raise ClockError(
                f"duration_s={duration_s!r} is shorter than one physics step "
                f"({self._dt_physics!r})"
            )
        self._step_index = 0
        self._time_s = 0.0

    # ------------------------------------------------------------------ access
    @property
    def dt_physics_s(self) -> float:
        return self._dt_physics

    @property
    def dt_control_s(self) -> float:
        return self._dt_control

    @property
    def dt_sensor_s(self) -> float:
        return self._dt_sensor

    @property
    def duration_s(self) -> float:
        return self._duration

    @property
    def step_index(self) -> int:
        """Physics steps completed so far, i.e. the index of the current step."""
        return self._step_index

    @property
    def time_s(self) -> float:
        """Simulated time at the start of the current step. **Never** a wall clock."""
        return self._time_s

    @property
    def total_steps(self) -> int:
        """Number of physics steps in the configured duration - derived, never stored."""
        return self._total_steps

    @property
    def control_every_steps(self) -> int:
        """Physics steps per control period - derived from the two periods (D-035)."""
        return self._control_every

    @property
    def sensor_every_steps(self) -> int:
        """Physics steps per sensor period - derived from the two periods."""
        return self._sensor_every

    @property
    def finished(self) -> bool:
        return self._step_index >= self._total_steps

    def current_step(self) -> SimulationStep:
        """The step about to be executed."""
        return SimulationStep(
            step_index=self._step_index, time_s=self._time_s, dt_physics_s=self._dt_physics
        )

    # ----------------------------------------------------------------- advance
    def advance(self) -> SimulationStep:
        """Move to the next physics step and return the step that was just completed.

        Time advances by ``dt_physics_s`` from the previous value rather than being
        recomputed as ``index * dt``: the two differ by accumulated rounding once the
        index is large, and adding one period each time keeps the step size exactly
        constant, which is what a fixed-step integrator assumes.
        """
        if self.finished:
            raise ClockError(
                f"the clock is finished: {self._step_index} of {self._total_steps} steps done"
            )
        completed = self.current_step()
        self._step_index += 1
        self._time_s += self._dt_physics
        return completed

    def is_control_step(self) -> bool:
        """Whether the **completed** step count has reached a control boundary."""
        return self._step_index % self._control_every == 0

    def is_sensor_step(self) -> bool:
        """Whether the **completed** step count has reached a sensor boundary."""
        return self._step_index % self._sensor_every == 0

    def reset(self) -> None:
        """Rewind to step 0. Explicit only.

        Deliberately *not* called by :meth:`advance` or by the scheduler's normal path:
        rewinding a clock mid-run silently makes an earlier and a later step share a
        timestamp. A caller that wants a second run should construct a second clock, so
        this exists for the one legitimate case - a scenario that explicitly restarts.
        """
        self._step_index = 0
        self._time_s = 0.0

    # --------------------------------------------------------------- internals
    @staticmethod
    def _require_integer_multiple(
        period_s: float, physics_s: float, period_name: str, physics_name: str
    ) -> int:
        ratio = period_s / physics_s
        rounded = round(ratio)
        if rounded < 1 or abs(ratio - rounded) > _RATIO_TOLERANCE * max(1.0, abs(ratio)):
            raise ClockError(
                f"{period_name}={period_s!r} must be an integer multiple of "
                f"{physics_name}={physics_s!r} (got {ratio!r} steps); a non-integer ratio "
                f"silently changes which cycle acts on stale data"
            )
        return rounded
