"""V1 actuator policy approved for Phase 6-5-d3-b.

The only implemented policy is ``HOLD_LAST_VALID_COMMAND``:

* ``AllocationResult`` is converted to a command and becomes the last valid command;
* ``AllocationFailure`` returns that command with ``HOLD`` when one exists;
* a failure before any success returns ``FAILED`` with no command.

The policy never creates a zero command, terminates a run, changes an allocation outcome,
or hides a failure.  Command construction is injected so this shared ``core`` module does
not depend upward on ``simulation.motors.RotorCommand``.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Generic, TypeVar

import numpy as np

from core.contracts.actuator import (
    ActuatorDecision,
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ActuatorFailureReason,
)
from core.mixer import AllocationFailure, AllocationResult

__all__ = ["V1ActuatorPolicy"]


CommandT = TypeVar("CommandT")


class V1ActuatorPolicy(Generic[CommandT]):
    """Stateful ``HOLD_LAST_VALID_COMMAND`` policy with explicit reset.

    ``command_factory`` is the assembly-owned conversion from a successful allocation's
    copied ``omega^2`` vector to the concrete immutable actuator command.  Injecting it
    keeps command ownership outside this contract layer and prevents a runtime dependency
    on the simulation package.
    """

    def __init__(self, *, command_factory: Callable[[np.ndarray], CommandT]) -> None:
        if not callable(command_factory):
            raise TypeError("command_factory must be callable")
        self._command_factory = command_factory
        self._last_valid_command: CommandT | None = None

    @property
    def last_valid_command(self) -> CommandT | None:
        """The most recent command built from an ``AllocationResult``, if any."""
        return self._last_valid_command

    def decide(
        self,
        *,
        allocation_outcome: AllocationResult | AllocationFailure,
        context: ActuatorDecisionContext,
        previous_actuator_state: object | None = None,
    ) -> ActuatorDecision[CommandT]:
        """Apply the approved V1 policy without modifying the allocation outcome.

        ``previous_actuator_state`` is accepted only for compatibility with the frozen
        :class:`ActuatorPolicyProtocol`.  HOLD uses the last valid *command*, never a motor
        state reconstructed as a command, so the value is deliberately not read.
        """
        del previous_actuator_state
        if not isinstance(context, ActuatorDecisionContext):
            raise TypeError("context must be an ActuatorDecisionContext")

        if isinstance(allocation_outcome, AllocationResult):
            command_input = np.array(
                allocation_outcome.rotor_speed_squared_radps2,
                dtype=float,
                copy=True,
            )
            command = self._command_factory(command_input)
            if command is None:
                raise TypeError("command_factory must return an actuator command, not None")
            self._last_valid_command = command
            return ActuatorDecision(
                command=command,
                status=ActuatorDecisionStatus.ACCEPTED,
                reason=None,
                context=context,
            )

        if not isinstance(allocation_outcome, AllocationFailure):
            raise TypeError(
                "allocation_outcome must be an AllocationResult or AllocationFailure"
            )

        if self._last_valid_command is None:
            return ActuatorDecision(
                command=None,
                status=ActuatorDecisionStatus.FAILED,
                reason=ActuatorFailureReason.ALLOCATION_FAILURE,
                context=context,
            )
        return ActuatorDecision(
            command=self._last_valid_command,
            status=ActuatorDecisionStatus.HOLD,
            reason=ActuatorFailureReason.ALLOCATION_FAILURE,
            context=context,
        )

    def reset(self) -> None:
        """Forget command history without modifying any external state or clock."""
        self._last_valid_command = None
