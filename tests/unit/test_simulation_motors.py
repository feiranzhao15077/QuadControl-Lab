"""Phase 6-3-a tests for the rotor interface and state objects."""

from __future__ import annotations

import math
import pathlib

import numpy as np
import pytest

from simulation.motors import (
    FirstOrderRotorModel,
    MotorCommandError,
    RotorCommand,
    RotorDynamicsSpec,
    RotorModelProtocol,
    RotorState,
    RotorStateError,
    RotorTimingError,
)
from tests.source_scan import executable_source, imported_modules

pytestmark = pytest.mark.unit

MOTOR_MODEL_PATH = (
    pathlib.Path(__file__).resolve().parents[2] / "simulation" / "motors" / "model.py"
)


@pytest.mark.parametrize("rotor_count", [1, 2, 4, 6, 8])
def test_command_and_state_are_generic_over_a_non_empty_rotor_axis(rotor_count: int) -> None:
    squared_speed = np.arange(1, rotor_count + 1, dtype=float) ** 2
    command = RotorCommand(rotor_speed_squared_radps2=squared_speed)
    state = RotorState.from_command(command)

    assert command.rotor_count == rotor_count
    assert state.rotor_count == rotor_count
    assert np.array_equal(state.rotor_speed_radps, np.arange(1, rotor_count + 1, dtype=float))
    assert np.array_equal(state.rotor_speed_squared_radps2, squared_speed)


def test_command_owns_an_immutable_copy_and_rejects_invalid_values() -> None:
    source = np.array([1.0, 4.0, 9.0, 16.0])
    command = RotorCommand(rotor_speed_squared_radps2=source)
    source[0] = 100.0

    assert command.rotor_speed_squared_radps2[0] == 1.0
    with pytest.raises((TypeError, ValueError)):
        command.rotor_speed_squared_radps2[0] = 2.0
    with pytest.raises(MotorCommandError, match="non-empty one-dimensional"):
        RotorCommand(rotor_speed_squared_radps2=np.empty(0))
    with pytest.raises(MotorCommandError, match="non-empty one-dimensional"):
        RotorCommand(rotor_speed_squared_radps2=np.ones((2, 2)))
    with pytest.raises(MotorCommandError, match="non-finite"):
        RotorCommand(rotor_speed_squared_radps2=np.array([1.0, math.nan]))
    with pytest.raises(MotorCommandError, match="cannot be negative"):
        RotorCommand(rotor_speed_squared_radps2=np.array([1.0, -1.0]))


def test_state_owns_an_immutable_copy_and_rejects_invalid_values() -> None:
    source = np.array([10.0, 20.0, 30.0, 40.0])
    state = RotorState(rotor_speed_radps=source)
    source[0] = 100.0

    assert state.rotor_speed_radps[0] == 10.0
    with pytest.raises((TypeError, ValueError)):
        state.rotor_speed_radps[0] = 2.0
    with pytest.raises(RotorStateError, match="non-empty one-dimensional"):
        RotorState(rotor_speed_radps=np.empty(0))
    with pytest.raises(RotorStateError, match="non-empty one-dimensional"):
        RotorState(rotor_speed_radps=np.ones((2, 2)))
    with pytest.raises(RotorStateError, match="non-finite"):
        RotorState(rotor_speed_radps=np.array([1.0, math.inf]))
    with pytest.raises(RotorStateError, match="non-negative"):
        RotorState(rotor_speed_radps=np.array([1.0, -1.0]))


def test_at_rest_keeps_four_as_the_scenario_default_but_accepts_any_rotor_count() -> None:
    default_state = RotorState.at_rest()
    six_rotors = RotorState.at_rest(rotor_count=6)

    assert default_state.rotor_count == 4
    assert np.array_equal(default_state.rotor_speed_radps, np.zeros(4))
    assert six_rotors.rotor_count == 6
    assert np.array_equal(six_rotors.rotor_speed_radps, np.zeros(6))
    with pytest.raises(RotorStateError, match="positive integer"):
        RotorState.at_rest(rotor_count=0)


def test_zero_time_constant_is_an_exact_quasi_static_branch() -> None:
    spec = RotorDynamicsSpec()
    command = RotorCommand(rotor_speed_squared_radps2=np.array([1.0, 4.0, 9.0, 16.0]))

    assert spec.tau_m_s == 0.0
    assert spec.quasi_static
    spec.validate_step(dt_s=0.001)
    state = RotorState.from_command(command)
    assert np.array_equal(state.rotor_speed_radps, command.rotor_speed_radps)


def test_positive_time_constant_selects_the_future_dynamic_path() -> None:
    spec = RotorDynamicsSpec(tau_m_s=0.02)
    assert not spec.quasi_static
    spec.validate_step(dt_s=0.001)


@pytest.mark.parametrize("tau_m_s", [-0.1, math.nan, math.inf, -math.inf])
def test_time_constant_must_be_non_negative_and_finite(tau_m_s: float) -> None:
    with pytest.raises(RotorTimingError, match="tau_m_s must be finite and >= 0"):
        RotorDynamicsSpec(tau_m_s=tau_m_s)


@pytest.mark.parametrize("dt_s", [0.0, -0.001, math.nan, math.inf, -math.inf])
def test_step_validation_rejects_invalid_dt_for_both_modes(dt_s: float) -> None:
    for spec in (RotorDynamicsSpec(tau_m_s=0.0), RotorDynamicsSpec(tau_m_s=0.02)):
        with pytest.raises(RotorTimingError, match="dt_s must be positive and finite"):
            spec.validate_step(dt_s=dt_s)


@pytest.mark.parametrize("dt_s", [0.02, 0.03])
def test_dynamic_step_validation_rejects_dt_over_tau(dt_s: float) -> None:
    with pytest.raises(RotorTimingError, match="dt_s / tau_m_s < 1"):
        RotorDynamicsSpec(tau_m_s=0.02).validate_step(dt_s=dt_s)


def test_model_protocol_remains_structural_without_a_concrete_model() -> None:
    class InterfaceStub:
        @property
        def tau_m_s(self) -> float:
            return 0.0

        def step(self, **kwargs: object) -> object:
            raise NotImplementedError

    assert isinstance(InterfaceStub(), RotorModelProtocol)


def test_first_order_model_satisfies_the_protocol() -> None:
    assert isinstance(
        FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        RotorModelProtocol,
    )


def test_quasi_static_step_is_exact_and_independent_of_old_speed(params) -> None:
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0))
    command = RotorCommand(
        rotor_speed_squared_radps2=np.array([100.0, 400.0, 900.0, 1600.0])
    )
    first = model.step(
        command=command,
        state=RotorState.at_rest(),
        params=params,
        dt_s=0.001,
    )
    second = model.step(
        command=command,
        state=RotorState(rotor_speed_radps=np.array([300.0, 400.0, 500.0, 600.0])),
        params=params,
        dt_s=0.001,
    )

    assert first.quasi_static
    assert second.quasi_static
    assert np.array_equal(first.state.rotor_speed_radps, command.rotor_speed_radps)
    assert np.array_equal(second.state.rotor_speed_radps, command.rotor_speed_radps)
    assert not first.saturation.was_limited


def test_dynamic_step_uses_the_explicit_euler_recurrence(params) -> None:
    tau_m_s = 0.02
    dt_s = 0.005
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=tau_m_s))
    state = RotorState(rotor_speed_radps=np.array([20.0, 40.0, 60.0, 80.0]))
    command = RotorCommand(
        rotor_speed_squared_radps2=np.array([100.0, 200.0, 300.0, 400.0]) ** 2
    )

    result = model.step(command=command, state=state, params=params, dt_s=dt_s)
    expected = state.rotor_speed_radps + (dt_s / tau_m_s) * (
        command.rotor_speed_radps - state.rotor_speed_radps
    )

    assert not result.quasi_static
    assert result.state.rotor_speed_radps == pytest.approx(expected, rel=1e-15)


def test_model_rejects_rotor_count_mismatch_without_adapting_inputs(params) -> None:
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec())
    command = RotorCommand(rotor_speed_squared_radps2=np.ones(3))

    with pytest.raises(RotorStateError, match="rotor count mismatch"):
        model.step(
            command=command,
            state=RotorState.at_rest(rotor_count=4),
            params=params,
            dt_s=0.001,
        )


def test_model_does_not_modify_command_state_or_their_source_arrays(params) -> None:
    command_source = np.array([100.0, 400.0, 900.0, 1600.0])
    state_source = np.array([2.0, 4.0, 6.0, 8.0])
    command = RotorCommand(rotor_speed_squared_radps2=command_source)
    state = RotorState(rotor_speed_radps=state_source)
    command_before = command.rotor_speed_squared_radps2.copy()
    state_before = state.rotor_speed_radps.copy()

    FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.02)).step(
        command=command,
        state=state,
        params=params,
        dt_s=0.001,
    )

    assert np.array_equal(command.rotor_speed_squared_radps2, command_before)
    assert np.array_equal(state.rotor_speed_radps, state_before)
    command_source[:] = 0.0
    state_source[:] = 0.0
    assert np.array_equal(command.rotor_speed_squared_radps2, command_before)
    assert np.array_equal(state.rotor_speed_radps, state_before)


def test_model_is_bit_deterministic_for_identical_inputs(params) -> None:
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.02))
    command = RotorCommand(
        rotor_speed_squared_radps2=np.array([100.0, 200.0, 300.0, 400.0]) ** 2
    )
    state = RotorState(rotor_speed_radps=np.array([20.0, 40.0, 60.0, 80.0]))

    first = model.step(command=command, state=state, params=params, dt_s=0.001)
    second = model.step(command=command, state=state, params=params, dt_s=0.001)

    assert np.array_equal(first.state.rotor_speed_radps, second.state.rotor_speed_radps)
    assert np.array_equal(first.saturation.clamped_radps2, second.saturation.clamped_radps2)


def test_model_requests_core_motor_saturation_and_preserves_the_record(params) -> None:
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec())
    omega_max = float(params.motor.omega_max_radps)
    command = RotorCommand(rotor_speed_squared_radps2=np.full(4, (2.0 * omega_max) ** 2))

    result = model.step(
        command=command,
        state=RotorState.at_rest(),
        params=params,
        dt_s=0.001,
    )

    assert result.saturation.was_limited
    assert np.all(result.saturation.clamped_high)
    assert result.state.rotor_speed_radps == pytest.approx(np.full(4, omega_max))


def test_step_result_contains_no_force_or_torque_output(params) -> None:
    result = FirstOrderRotorModel(spec=RotorDynamicsSpec()).step(
        command=RotorCommand(rotor_speed_squared_radps2=np.ones(4)),
        state=RotorState.at_rest(),
        params=params,
        dt_s=0.001,
    )
    assert not hasattr(result, "forces")
    assert not hasattr(result, "torque")


def test_rotor_state_exposes_mapping_input_but_does_not_own_the_mapping() -> None:
    state = RotorState(rotor_speed_radps=np.array([1.0, 2.0, 3.0, 4.0]))

    assert np.array_equal(
        state.rotor_speed_squared_radps2,
        np.array([1.0, 4.0, 9.0, 16.0]),
    )
    assert not hasattr(state, "forces")
    assert not hasattr(state, "thrust_N")
    assert not hasattr(state, "torque_Nm")


def test_motor_saturation_record_is_not_allocation_or_controller_status(params) -> None:
    omega_max = float(params.motor.omega_max_radps)
    result = FirstOrderRotorModel(spec=RotorDynamicsSpec()).step(
        command=RotorCommand(rotor_speed_squared_radps2=np.full(4, (2.0 * omega_max) ** 2)),
        state=RotorState.at_rest(),
        params=params,
        dt_s=0.001,
    )

    assert result.saturation.was_limited
    assert not hasattr(result.saturation, "allocation_ok")
    assert not hasattr(result.saturation, "allocation_failed")
    assert not hasattr(result.saturation, "controller_saturated")


def test_motor_interface_has_no_runtime_dependency_on_frozen_or_upper_layers() -> None:
    runtime_imports = imported_modules(MOTOR_MODEL_PATH, runtime_only=True)
    forbidden = (
        "core.mixer",
        "controllers",
        "experiments",
        "configs",
        "simulation.scheduler",
        "simulation.runner",
    )
    assert not any(
        module == root or module.startswith(f"{root}.")
        for root in forbidden
        for module in runtime_imports
    )
    assert "ParamLoader" not in executable_source(MOTOR_MODEL_PATH)
