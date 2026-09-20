"""Cross-layer contract tests from rotor state to the frozen core motor mapping."""

from __future__ import annotations

import numpy as np
import pytest

from core.motor import MotorModelError, rotor_forces, rotor_spin_signs
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)

pytestmark = pytest.mark.physics


def assert_same_forces(actual, expected) -> None:
    assert actual.thrust_N == pytest.approx(expected.thrust_N)
    assert actual.drag_torque_Nm == pytest.approx(expected.drag_torque_Nm)
    assert actual.yaw_torque_body_Nm == pytest.approx(expected.yaw_torque_body_Nm)
    assert actual.total_thrust_N == pytest.approx(expected.total_thrust_N)
    assert actual.total_yaw_torque_body_Nm == pytest.approx(
        expected.total_yaw_torque_body_Nm
    )
    assert np.array_equal(actual.above_omega_max, expected.above_omega_max)
    assert np.array_equal(actual.below_omega_min, expected.below_omega_min)


def test_quasi_static_state_maps_to_the_same_forces_as_its_command(params) -> None:
    command = RotorCommand(
        rotor_speed_squared_radps2=np.array([100.0, 400.0, 900.0, 1600.0])
    )
    state = RotorState.from_command(command)

    from_state = rotor_forces(state.rotor_speed_squared_radps2, params)
    from_command = rotor_forces(command.rotor_speed_squared_radps2, params)

    assert np.array_equal(state.rotor_speed_squared_radps2, command.rotor_speed_squared_radps2)
    assert_same_forces(from_state, from_command)


def test_dynamic_state_not_command_drives_the_force_mapping(params) -> None:
    command = RotorCommand(rotor_speed_squared_radps2=np.full(4, 200.0**2))
    result = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.02)).step(
        command=command,
        state=RotorState(rotor_speed_radps=np.full(4, 100.0)),
        params=params,
        dt_s=0.001,
    )

    state_forces = rotor_forces(result.state.rotor_speed_squared_radps2, params)
    command_forces = rotor_forces(command.rotor_speed_squared_radps2, params)

    assert not np.array_equal(result.state.rotor_speed_radps, command.rotor_speed_radps)
    assert not np.array_equal(state_forces.thrust_N, command_forces.thrust_N)
    assert state_forces.total_thrust_N < command_forces.total_thrust_N


def test_state_mapping_preserves_the_frozen_thrust_and_reaction_channels(params) -> None:
    state = RotorState(rotor_speed_radps=np.array([100.0, 200.0, 300.0, 400.0]))
    speed_squared = state.rotor_speed_squared_radps2
    forces = rotor_forces(speed_squared, params)
    expected_thrust = params.motor.thrust_coefficient_kT_N_per_radps2 * speed_squared
    expected_drag = params.motor.torque_coefficient_kQ_Nm_per_radps2 * speed_squared
    expected_yaw = -rotor_spin_signs(params) * expected_drag

    assert forces.thrust_N == pytest.approx(expected_thrust)
    assert forces.drag_torque_Nm == pytest.approx(expected_drag)
    assert forces.yaw_torque_body_Nm == pytest.approx(expected_yaw)


def test_state_limiting_record_is_distinct_from_core_force_window_reporting(params) -> None:
    omega_max = float(params.motor.omega_max_radps)
    result = FirstOrderRotorModel(spec=RotorDynamicsSpec()).step(
        command=RotorCommand(rotor_speed_squared_radps2=np.full(4, (2.0 * omega_max) ** 2)),
        state=RotorState.at_rest(),
        params=params,
        dt_s=0.001,
    )
    forces = rotor_forces(result.state.rotor_speed_squared_radps2, params)

    assert result.saturation.was_limited
    assert np.all(result.saturation.clamped_high)
    assert np.array_equal(
        result.state.rotor_speed_squared_radps2,
        result.saturation.clamped_radps2,
    )
    assert forces.above_omega_max.shape == result.saturation.clamped_high.shape
    assert forces.below_omega_min.shape == result.saturation.clamped_low.shape


def test_core_mapping_rejects_a_state_that_does_not_match_parameter_geometry(params) -> None:
    six_rotors = RotorState.at_rest(rotor_count=6)
    with pytest.raises(MotorModelError, match="expected 4 rotor commands"):
        rotor_forces(six_rotors.rotor_speed_squared_radps2, params)
