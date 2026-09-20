"""Tests for the approved V1 HOLD_LAST_VALID_COMMAND actuator policy."""

from __future__ import annotations

import ast
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ActuatorFailureReason,
    ActuatorPolicyProtocol,
    V1ActuatorPolicy,
)
from core.mixer import (
    AllocationFailure,
    AllocationFailureReason,
    AllocationResult,
    Wrench,
)


@dataclass(frozen=True, slots=True)
class _Command:
    rotor_speed_squared_radps2: np.ndarray

    def __post_init__(self) -> None:
        frozen = np.array(self.rotor_speed_squared_radps2, dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "rotor_speed_squared_radps2", frozen)


def _context(step_index: int = 1) -> ActuatorDecisionContext:
    return ActuatorDecisionContext(step_index=step_index, time_s=step_index * 0.001)


def _wrench(thrust: float = 4.0) -> Wrench:
    return Wrench(total_thrust_N=thrust, torque_body_Nm=np.zeros(3))


def _success(values: tuple[float, ...] = (1.0, 2.0, 3.0, 4.0)) -> AllocationResult:
    speeds = np.array(values)
    requested = _wrench()
    return AllocationResult(
        status="exact",
        rotor_speed_squared_radps2=speeds,
        alpha=1.0,
        requested_wrench=requested,
        raw_allocation_n0=speeds.copy(),
        achieved_wrench=requested,
        violation_index=(),
    )


def _failure(
    reason: AllocationFailureReason = AllocationFailureReason.NEGATIVE_COMPONENT,
) -> AllocationFailure:
    return AllocationFailure(
        requested_wrench=_wrench(),
        raw_allocation_n0=np.array([-1.0, 2.0, 3.0, 4.0]),
        violation_index=(0,),
        failure_reason=reason,
    )


def _policy() -> V1ActuatorPolicy[_Command]:
    return V1ActuatorPolicy(command_factory=_Command)


def test_first_success_saves_and_accepts_the_new_command() -> None:
    policy = _policy()
    outcome = _success()
    context = _context()

    decision = policy.decide(allocation_outcome=outcome, context=context)

    assert decision.status is ActuatorDecisionStatus.ACCEPTED
    assert decision.reason is None
    assert decision.command is policy.last_valid_command
    assert decision.context is context
    assert decision.command is not None
    np.testing.assert_array_equal(
        decision.command.rotor_speed_squared_radps2,
        outcome.rotor_speed_squared_radps2,
    )


@pytest.mark.parametrize("reason", list(AllocationFailureReason))
def test_failure_holds_the_last_valid_command_and_preserves_failure(
    reason: AllocationFailureReason,
) -> None:
    policy = _policy()
    accepted = policy.decide(allocation_outcome=_success(), context=_context(1))
    failure = _failure(reason)
    context = _context(2)

    decision = policy.decide(allocation_outcome=failure, context=context)

    assert decision.status is ActuatorDecisionStatus.HOLD
    assert decision.command is accepted.command
    assert decision.command is policy.last_valid_command
    assert decision.reason is ActuatorFailureReason.ALLOCATION_FAILURE
    assert decision.context is context
    assert failure.failure_reason is reason


def test_first_failure_without_history_returns_failed_and_no_command() -> None:
    policy = _policy()
    failure = _failure()

    decision = policy.decide(allocation_outcome=failure, context=_context())

    assert decision.status is ActuatorDecisionStatus.FAILED
    assert decision.command is None
    assert decision.reason is ActuatorFailureReason.ALLOCATION_FAILURE
    assert policy.last_valid_command is None


def test_recovery_replaces_the_held_command_with_the_new_success() -> None:
    policy = _policy()
    first = policy.decide(allocation_outcome=_success(), context=_context(1))
    held = policy.decide(allocation_outcome=_failure(), context=_context(2))

    recovered = policy.decide(
        allocation_outcome=_success((10.0, 20.0, 30.0, 40.0)),
        context=_context(3),
    )

    assert held.command is first.command
    assert recovered.status is ActuatorDecisionStatus.ACCEPTED
    assert recovered.command is policy.last_valid_command
    assert recovered.command is not first.command
    assert recovered.command is not None
    np.testing.assert_array_equal(
        recovered.command.rotor_speed_squared_radps2,
        [10.0, 20.0, 30.0, 40.0],
    )


def test_reset_clears_history_and_the_next_failure_has_no_command() -> None:
    policy = _policy()
    policy.decide(allocation_outcome=_success(), context=_context(1))

    policy.reset()
    decision = policy.decide(allocation_outcome=_failure(), context=_context(2))

    assert policy.last_valid_command is None
    assert decision.status is ActuatorDecisionStatus.FAILED
    assert decision.command is None


def test_policy_does_not_modify_success_input_even_if_factory_mutates_its_copy() -> None:
    outcome = _success()
    before_command = outcome.rotor_speed_squared_radps2.copy()
    before_raw = outcome.raw_allocation_n0.copy()

    def mutating_factory(values: np.ndarray) -> _Command:
        values[0] = 999.0
        return _Command(values)

    policy = V1ActuatorPolicy(command_factory=mutating_factory)

    policy.decide(allocation_outcome=outcome, context=_context())

    np.testing.assert_array_equal(outcome.rotor_speed_squared_radps2, before_command)
    np.testing.assert_array_equal(outcome.raw_allocation_n0, before_raw)


def test_policy_does_not_modify_or_hide_failure_input() -> None:
    policy = _policy()
    failure = _failure(AllocationFailureReason.EMPTY_SCALING_INTERVAL)
    before_raw = failure.raw_allocation_n0.copy()
    before_indices = failure.violation_index

    decision = policy.decide(allocation_outcome=failure, context=_context())

    np.testing.assert_array_equal(failure.raw_allocation_n0, before_raw)
    assert failure.violation_index == before_indices
    assert failure.failure_reason is AllocationFailureReason.EMPTY_SCALING_INTERVAL
    assert decision.reason is ActuatorFailureReason.ALLOCATION_FAILURE


def test_failure_never_calls_factory_or_creates_a_zero_command() -> None:
    calls = 0

    def factory(values: np.ndarray) -> _Command:
        nonlocal calls
        calls += 1
        return _Command(values)

    policy = V1ActuatorPolicy(command_factory=factory)

    decision = policy.decide(allocation_outcome=_failure(), context=_context())

    assert calls == 0
    assert decision.command is None


def test_policy_rejects_unknown_allocation_outcomes() -> None:
    policy = _policy()

    with pytest.raises(TypeError, match="AllocationResult or AllocationFailure"):
        policy.decide(allocation_outcome=object(), context=_context())  # type: ignore[arg-type]


def test_policy_requires_factory_to_return_a_command() -> None:
    policy: V1ActuatorPolicy[object] = V1ActuatorPolicy(command_factory=lambda values: None)

    with pytest.raises(TypeError, match="not None"):
        policy.decide(allocation_outcome=_success(), context=_context())


def test_policy_satisfies_the_frozen_protocol_without_using_actuator_state() -> None:
    policy: ActuatorPolicyProtocol[_Command, object] = _policy()

    assert isinstance(policy, ActuatorPolicyProtocol)
    decision = policy.decide(
        allocation_outcome=_success(),
        previous_actuator_state=object(),
        context=_context(),
    )
    assert decision.status is ActuatorDecisionStatus.ACCEPTED


def test_policy_module_has_no_simulation_dependency() -> None:
    policy_path = Path("core/contracts/actuator_policy.py")
    tree = ast.parse(policy_path.read_text(encoding="utf-8"))
    imported_roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            imported_roots.add(node.module.split(".", maxsplit=1)[0])

    assert "simulation" not in imported_roots
