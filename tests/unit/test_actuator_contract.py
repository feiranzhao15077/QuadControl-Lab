"""Contract tests for the D-065 actuator policy boundary."""

from __future__ import annotations

from dataclasses import FrozenInstanceError
from inspect import signature

import numpy as np
import pytest

from core.contracts import (
    ActuatorDecision,
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ActuatorFailureReason,
    ActuatorPolicyProtocol,
)
from core.mixer import AllocationFailure, AllocationResult
from simulation.motors import RotorCommand, RotorState


def _context(*, step_index: int = 4, time_s: float = 0.004) -> ActuatorDecisionContext:
    return ActuatorDecisionContext(step_index=step_index, time_s=time_s)


def _command() -> RotorCommand:
    return RotorCommand(rotor_speed_squared_radps2=np.array([1.0, 2.0, 3.0, 4.0]))


def test_accepted_decision_carries_an_explicit_command_without_failure_reason() -> None:
    command = _command()

    decision = ActuatorDecision(
        command=command,
        status=ActuatorDecisionStatus.ACCEPTED,
        reason=None,
        context=_context(),
    )

    assert decision.command is command
    assert decision.status is ActuatorDecisionStatus.ACCEPTED
    assert decision.reason is None
    assert decision.context == _context()


def test_hold_decision_carries_the_explicit_command_and_reason() -> None:
    command = _command()

    decision = ActuatorDecision(
        command=command,
        status=ActuatorDecisionStatus.HOLD,
        reason=ActuatorFailureReason.ALLOCATION_FAILURE,
        context=_context(),
    )

    assert decision.command is command
    assert decision.reason is ActuatorFailureReason.ALLOCATION_FAILURE


@pytest.mark.parametrize(
    "status",
    [ActuatorDecisionStatus.REJECTED, ActuatorDecisionStatus.FAILED],
)
def test_non_command_decisions_require_an_explicit_reason(
    status: ActuatorDecisionStatus,
) -> None:
    decision: ActuatorDecision[RotorCommand] = ActuatorDecision(
        command=None,
        status=status,
        reason=ActuatorFailureReason.ALLOCATION_FAILURE,
        context=_context(),
    )

    assert decision.command is None
    assert decision.reason is ActuatorFailureReason.ALLOCATION_FAILURE


def test_status_has_the_frozen_members() -> None:
    assert {status.value for status in ActuatorDecisionStatus} == {
        "ACCEPTED",
        "HOLD",
        "REJECTED",
        "FAILED",
    }


@pytest.mark.parametrize("status", ["ACCEPTED", "HOLD", "REJECTED", "FAILED", None])
def test_status_rejects_non_enum_values(status: object) -> None:
    with pytest.raises(TypeError, match="ActuatorDecisionStatus"):
        ActuatorDecision(
            command=_command(),
            status=status,  # type: ignore[arg-type]
            reason=None,
            context=_context(),
        )


def test_failure_reasons_remain_four_independent_categories() -> None:
    assert {reason.value for reason in ActuatorFailureReason} == {
        "ALLOCATION_FAILURE",
        "CONTROLLER_SATURATION",
        "MOTOR_LIMITING",
        "PHYSICAL_LIMITATION",
    }


@pytest.mark.parametrize("reason", list(ActuatorFailureReason))
def test_each_failure_category_remains_explicit_in_a_failed_decision(
    reason: ActuatorFailureReason,
) -> None:
    decision: ActuatorDecision[RotorCommand] = ActuatorDecision(
        command=None,
        status=ActuatorDecisionStatus.FAILED,
        reason=reason,
        context=_context(),
    )

    assert decision.reason is reason


def test_reason_rejects_strings_and_generic_fault_flags() -> None:
    with pytest.raises(TypeError, match="ActuatorFailureReason"):
        ActuatorDecision(
            command=None,
            status=ActuatorDecisionStatus.FAILED,
            reason="FAULT",  # type: ignore[arg-type]
            context=_context(),
        )


@pytest.mark.parametrize(
    ("command", "status", "reason", "message"),
    [
        (None, ActuatorDecisionStatus.ACCEPTED, None, "requires an explicit"),
        (
            _command(),
            ActuatorDecisionStatus.ACCEPTED,
            ActuatorFailureReason.ALLOCATION_FAILURE,
            "cannot carry",
        ),
        (_command(), ActuatorDecisionStatus.HOLD, None, "requires an explicit failure"),
        (None, ActuatorDecisionStatus.HOLD, ActuatorFailureReason.ALLOCATION_FAILURE, "HOLD"),
        (None, ActuatorDecisionStatus.REJECTED, None, "requires an explicit failure"),
        (
            _command(),
            ActuatorDecisionStatus.REJECTED,
            ActuatorFailureReason.ALLOCATION_FAILURE,
            "cannot carry",
        ),
        (None, ActuatorDecisionStatus.FAILED, None, "requires an explicit failure"),
        (
            _command(),
            ActuatorDecisionStatus.FAILED,
            ActuatorFailureReason.ALLOCATION_FAILURE,
            "cannot carry",
        ),
    ],
)
def test_command_optional_semantics_prevent_implicit_success(
    command: RotorCommand | None,
    status: ActuatorDecisionStatus,
    reason: ActuatorFailureReason | None,
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        ActuatorDecision(
            command=command,
            status=status,
            reason=reason,
            context=_context(),
        )


def test_decision_and_context_are_immutable() -> None:
    decision = ActuatorDecision(
        command=_command(),
        status=ActuatorDecisionStatus.ACCEPTED,
        reason=None,
        context=_context(),
    )

    with pytest.raises(FrozenInstanceError):
        decision.status = ActuatorDecisionStatus.FAILED  # type: ignore[misc]
    with pytest.raises(FrozenInstanceError):
        decision.context.time_s = 1.0  # type: ignore[misc]
    assert decision.command is not None
    with pytest.raises(ValueError):
        decision.command.rotor_speed_squared_radps2[0] = 99.0


@pytest.mark.parametrize("time_s", [0.0, 1, 0.125])
def test_context_accepts_finite_non_negative_simulation_time(time_s: float) -> None:
    context = _context(time_s=time_s)

    assert context.time_s == float(time_s)
    assert isinstance(context.time_s, float)


@pytest.mark.parametrize("time_s", [-1.0, float("nan"), float("inf"), -float("inf")])
def test_context_rejects_invalid_timestamps(time_s: float) -> None:
    with pytest.raises(ValueError, match="finite and non-negative"):
        _context(time_s=time_s)


@pytest.mark.parametrize("time_s", [True, "0.0", None])
def test_context_rejects_non_real_timestamps(time_s: object) -> None:
    with pytest.raises(TypeError, match="simulation-time"):
        ActuatorDecisionContext(step_index=0, time_s=time_s)  # type: ignore[arg-type]


@pytest.mark.parametrize("step_index", [-1, -10])
def test_context_rejects_negative_step_indices(step_index: int) -> None:
    with pytest.raises(ValueError, match="non-negative"):
        _context(step_index=step_index)


@pytest.mark.parametrize("step_index", [True, 1.0, "1"])
def test_context_rejects_non_integer_step_indices(step_index: object) -> None:
    with pytest.raises(TypeError, match="must be an int"):
        ActuatorDecisionContext(step_index=step_index, time_s=0.0)  # type: ignore[arg-type]


class _PolicyStub:
    def decide(
        self,
        *,
        allocation_outcome: AllocationResult | AllocationFailure,
        previous_actuator_state: RotorState | None,
        context: ActuatorDecisionContext,
    ) -> ActuatorDecision[RotorCommand]:
        del allocation_outcome, previous_actuator_state
        return ActuatorDecision(
            command=_command(),
            status=ActuatorDecisionStatus.ACCEPTED,
            reason=None,
            context=context,
        )


def test_policy_stub_satisfies_the_runtime_protocol() -> None:
    policy: ActuatorPolicyProtocol[RotorCommand, RotorState] = _PolicyStub()

    assert isinstance(policy, ActuatorPolicyProtocol)


def test_policy_protocol_freezes_the_boundary_signature() -> None:
    parameters = tuple(signature(ActuatorPolicyProtocol.decide).parameters)

    assert parameters == (
        "self",
        "allocation_outcome",
        "previous_actuator_state",
        "context",
    )


def test_contract_module_has_no_runtime_simulation_dependency() -> None:
    import core.contracts.actuator as actuator_contract

    assert all(not name.startswith("simulation") for name in actuator_contract.__dict__)
