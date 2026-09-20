"""Actuator decision contracts frozen by D-065.

The contracts in this module describe the boundary

``AllocationResult | AllocationFailure -> ActuatorPolicy -> ActuatorDecision``.

They do not implement a policy, choose a V1 failure action, construct a rotor command,
advance actuator state, connect a plant, or own simulation time.  Generic command and
state types keep this shared ``core`` contract independent of ``simulation`` while still
allowing a future assembly to bind it to ``RotorCommand`` and ``RotorState``.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from math import isfinite
from typing import Generic, Protocol, TypeVar, runtime_checkable

from core.mixer import AllocationFailure, AllocationResult

__all__ = [
    "ActuatorDecision",
    "ActuatorDecisionContext",
    "ActuatorDecisionStatus",
    "ActuatorFailureReason",
    "ActuatorPolicyProtocol",
]


class ActuatorDecisionStatus(StrEnum):
    """Outcome category selected by a future actuator policy."""

    ACCEPTED = "ACCEPTED"
    HOLD = "HOLD"
    REJECTED = "REJECTED"
    FAILED = "FAILED"


class ActuatorFailureReason(StrEnum):
    """Independent limitation categories; deliberately not one fault flag."""

    ALLOCATION_FAILURE = "ALLOCATION_FAILURE"
    CONTROLLER_SATURATION = "CONTROLLER_SATURATION"
    MOTOR_LIMITING = "MOTOR_LIMITING"
    PHYSICAL_LIMITATION = "PHYSICAL_LIMITATION"


@dataclass(frozen=True, slots=True)
class ActuatorDecisionContext:
    """Simulation-time provenance for one actuator decision.

    The context stores the explicit simulation step and timestamp only.  It has no wall
    clock and no derived age or elapsed-time state.
    """

    step_index: int
    time_s: float

    def __post_init__(self) -> None:
        if type(self.step_index) is not int:
            raise TypeError("step_index must be an int")
        if self.step_index < 0:
            raise ValueError("step_index must be non-negative")
        if isinstance(self.time_s, bool) or not isinstance(self.time_s, (int, float)):
            raise TypeError("time_s must be a real simulation-time value")
        time_s = float(self.time_s)
        if not isfinite(time_s) or time_s < 0.0:
            raise ValueError("time_s must be finite and non-negative")
        object.__setattr__(self, "time_s", time_s)


CommandT_co = TypeVar("CommandT_co", covariant=True)
ActuatorStateT_contra = TypeVar("ActuatorStateT_contra", contravariant=True)


@dataclass(frozen=True, slots=True)
class ActuatorDecision(Generic[CommandT_co]):
    """Immutable output of a future actuator policy.

    ``command`` is optional because D-065 explicitly defers the V1 failure action.  The
    status/reason invariants prevent an absent command or a failure reason from being
    presented as implicit success:

    * ``ACCEPTED`` requires a command and forbids a failure reason;
    * ``HOLD`` requires both a command and an explicit reason;
    * ``REJECTED`` and ``FAILED`` require a reason and forbid a command.

    The bound command type must itself be immutable.  The current ``RotorCommand`` already
    satisfies that requirement, but it is not imported here because ``core`` must not
    depend upward on ``simulation``.
    """

    command: CommandT_co | None
    status: ActuatorDecisionStatus
    reason: ActuatorFailureReason | None
    context: ActuatorDecisionContext

    def __post_init__(self) -> None:
        if not isinstance(self.status, ActuatorDecisionStatus):
            raise TypeError("status must be an ActuatorDecisionStatus")
        if self.reason is not None and not isinstance(self.reason, ActuatorFailureReason):
            raise TypeError("reason must be an ActuatorFailureReason or None")
        if not isinstance(self.context, ActuatorDecisionContext):
            raise TypeError("context must be an ActuatorDecisionContext")

        if self.status is ActuatorDecisionStatus.ACCEPTED:
            if self.command is None:
                raise ValueError("ACCEPTED requires an explicit actuator command")
            if self.reason is not None:
                raise ValueError("ACCEPTED cannot carry a failure reason")
            return

        if self.reason is None:
            raise ValueError(f"{self.status.value} requires an explicit failure reason")
        if self.status is ActuatorDecisionStatus.HOLD:
            if self.command is None:
                raise ValueError("HOLD requires the explicit command being held")
            return
        if self.command is not None:
            raise ValueError(f"{self.status.value} cannot carry an actuator command")


@runtime_checkable
class ActuatorPolicyProtocol(Protocol[CommandT_co, ActuatorStateT_contra]):
    """Structural interface for a future, separately approved actuator policy.

    The protocol does not prescribe hold, zero, rejection, termination, or any other
    action.  It only fixes the inputs and output of the policy boundary.
    """

    def decide(
        self,
        *,
        allocation_outcome: AllocationResult | AllocationFailure,
        previous_actuator_state: ActuatorStateT_contra | None,
        context: ActuatorDecisionContext,
    ) -> ActuatorDecision[CommandT_co]:
        """Return one explicit decision without mutating the supplied inputs."""
        ...
