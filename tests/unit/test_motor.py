"""Unit tests for the motor and propeller model.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
From ``docs/theory/motor_model.md``:

* M-2/M-19  T_i = k_T n_i                       (n = omega^2)
* M-3       Q_i = k_Q n_i                       (magnitude)
* M-4       reaction about +z_b is -s_i Q_i     (angular momentum conservation)
* M-5/M-6   T = k_T sum n ;  tau_z,drag = -k_Q sum s_i n_i
* M-7       rho_TQ = k_Q / k_T  [m]
* M-9       TWR = T_max / (m g)
* M-10      explicit speed window, and the limit must be *reported*
* M-11/M-12 thrust bounds and maximum collective thrust
* M-14/M-15 hover speed and hover command
* M-18      omega = sqrt(n)

Interface ruling D-022 (allocator emits n), ruling AS-1 (quasi-static, no lag) and
the AS-4/AS-5 principle (no clip, no silent modification) are all asserted here.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from core.motor import (
    MotorModelError,
    collective_thrust_N,
    hover_command,
    hover_rotor_speed_radps,
    hover_rotor_speed_squared_radps2,
    max_collective_thrust_N,
    rotor_drag_torque_Nm,
    rotor_forces,
    rotor_spin_signs,
    rotor_thrust_N,
    saturate_rotor_speed_squared,
    thrust_to_weight_ratio,
    torque_to_thrust_ratio_m,
    yaw_torque_from_drag_Nm,
)
from core.params import ParamLoader
from tests.fixtures import synthetic_param_mapping

pytestmark = pytest.mark.unit

ROTOR_COUNT = 4


@pytest.fixture
def motor_params():
    return ParamLoader().from_mapping(synthetic_param_mapping())


def hover_speeds(motor_params) -> np.ndarray:
    return np.full(ROTOR_COUNT, hover_rotor_speed_squared_radps2(motor_params))


# ---------------------------------------------------------------------------
# M-2 / M-3 / M-19 : the quadratic laws, expressed in n
# ---------------------------------------------------------------------------
def test_rotor_thrust__is_linear_in_speed_squared(motor_params) -> None:
    n = np.array([1.0e4, 2.0e4, 3.0e4, 4.0e4])
    kt = motor_params.motor.thrust_coefficient_kT_N_per_radps2
    assert np.allclose(rotor_thrust_N(n, motor_params), kt * n, rtol=1e-15)


def test_rotor_drag_torque__is_linear_in_speed_squared(motor_params) -> None:
    n = np.array([1.0e4, 2.0e4, 3.0e4, 4.0e4])
    kq = motor_params.motor.torque_coefficient_kQ_Nm_per_radps2
    assert np.allclose(rotor_drag_torque_Nm(n, motor_params), kq * n, rtol=1e-15)


def test_rotor_thrust__scales_with_the_square_of_speed(motor_params) -> None:
    # M-2 written in omega: doubling omega must quadruple thrust.
    omega = np.array([200.0, 300.0, 400.0, 500.0])
    assert np.allclose(
        rotor_thrust_N(omega**2, motor_params),
        4.0 * rotor_thrust_N((omega / 2.0) ** 2, motor_params),
        rtol=1e-15,
    )


def test_collective_thrust__is_the_sum_of_rotor_thrusts(motor_params) -> None:
    n = np.array([1.0e4, 2.0e4, 3.0e4, 4.0e4])
    assert collective_thrust_N(n, motor_params) == pytest.approx(
        float(np.sum(rotor_thrust_N(n, motor_params)))
    )


# ---------------------------------------------------------------------------
# M-4 / M-6 : the drag-torque reaction sign
# ---------------------------------------------------------------------------
def test_spin_signs__frozen_x_layout__alternate_around_the_frame(motor_params) -> None:
    # CF-3 / mixer_model.md §2.2: adjacent rotors differ, diagonals agree.
    signs = rotor_spin_signs(motor_params)
    assert signs.tolist() == [-1.0, 1.0, -1.0, 1.0]
    for index in range(ROTOR_COUNT):
        assert signs[index] * signs[(index + 1) % ROTOR_COUNT] == -1.0
    assert signs[0] == signs[2] and signs[1] == signs[3]


def test_yaw_torque__equal_rotor_speeds__cancels() -> None:
    # Hover: the two spin directions balance, so the *net* drag torque about z is
    # zero. Individual rotors still carry their own torque (M-4).
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    yaw = yaw_torque_from_drag_Nm(hover_speeds(params), params)
    assert np.all(np.abs(yaw) > 0.0)
    assert float(np.sum(yaw)) == pytest.approx(0.0, abs=1e-18)


def test_yaw_torque__cw_pair_faster__pushes_the_body_counter_clockwise() -> None:
    # Rotors 0 and 2 spin CW (s = -1); speeding them up must yield +tau_z
    # ("nose left"), which is angular-momentum conservation (M-4).
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    n = hover_speeds(params).copy()
    n[0] += 1.0e4
    n[2] += 1.0e4
    total = float(np.sum(yaw_torque_from_drag_Nm(n, params)))
    assert total > 0.0


def test_yaw_torque__ccw_pair_faster__pushes_the_body_clockwise() -> None:
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    n = hover_speeds(params).copy()
    n[1] += 1.0e4
    n[3] += 1.0e4
    assert float(np.sum(yaw_torque_from_drag_Nm(n, params))) < 0.0


def test_yaw_torque__magnitude__matches_the_signed_sum_formula() -> None:
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    n = np.array([1.0e4, 2.0e4, 3.0e4, 4.0e4])
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    signs = rotor_spin_signs(params)
    assert np.allclose(yaw_torque_from_drag_Nm(n, params), -signs * kq * n, rtol=1e-15)


# ---------------------------------------------------------------------------
# M-7 / M-9 / M-11 / M-12 : derived quantities
# ---------------------------------------------------------------------------
def test_torque_to_thrust_ratio__is_the_coefficient_ratio(motor_params) -> None:
    assert torque_to_thrust_ratio_m(motor_params) == pytest.approx(
        motor_params.motor.torque_coefficient_kQ_Nm_per_radps2
        / motor_params.motor.thrust_coefficient_kT_N_per_radps2
    )


def test_max_collective_thrust__matches_the_closed_form(motor_params) -> None:
    expected = (
        motor_params.frame.rotor_count
        * motor_params.motor.thrust_coefficient_kT_N_per_radps2
        * motor_params.motor.omega_max_radps**2
    )
    assert max_collective_thrust_N(motor_params) == pytest.approx(expected)


def test_max_collective_thrust__is_reached_at_the_speed_ceiling(motor_params) -> None:
    ceiling = np.full(ROTOR_COUNT, motor_params.motor.omega_max_radps**2)
    assert collective_thrust_N(ceiling, motor_params) == pytest.approx(
        max_collective_thrust_N(motor_params), rel=1e-12
    )


def test_thrust_to_weight_ratio__exceeds_one_for_a_flyable_vehicle(motor_params) -> None:
    assert thrust_to_weight_ratio(motor_params) > 1.0


def test_thrust_to_weight_ratio__matches_max_thrust_over_weight(motor_params) -> None:
    weight = motor_params.body.mass_kg * motor_params.environment.gravity_mps2
    assert thrust_to_weight_ratio(motor_params) == pytest.approx(
        max_collective_thrust_N(motor_params) / weight
    )


# ---------------------------------------------------------------------------
# M-14 / M-15 / D-22 : hover
# ---------------------------------------------------------------------------
def test_hover_speed_squared__matches_m_g_over_n_kt(motor_params) -> None:
    expected = (
        motor_params.body.mass_kg
        * motor_params.environment.gravity_mps2
        / (motor_params.frame.rotor_count * motor_params.motor.thrust_coefficient_kT_N_per_radps2)
    )
    assert hover_rotor_speed_squared_radps2(motor_params) == pytest.approx(expected)


def test_hover_speed__is_the_square_root_of_the_squared_form(motor_params) -> None:
    assert hover_rotor_speed_radps(motor_params) == pytest.approx(
        np.sqrt(hover_rotor_speed_squared_radps2(motor_params))
    )


def test_hover__equal_speeds__produce_exactly_the_weight(motor_params) -> None:
    # M-14: hover speeds fed back through the motor model must give m g.
    thrust = collective_thrust_N(hover_speeds(motor_params), motor_params)
    assert thrust == pytest.approx(
        motor_params.body.mass_kg * motor_params.environment.gravity_mps2, rel=1e-12
    )


def test_hover_command__inverts_the_command_mapping(motor_params) -> None:
    # M-15 with M-13: u_hover must reproduce omega_hover.
    u = hover_command(motor_params)
    omega_min = motor_params.motor.omega_min_radps
    span = motor_params.motor.omega_max_radps - omega_min
    assert omega_min + u * span == pytest.approx(hover_rotor_speed_radps(motor_params))


def test_hover_command__lies_inside_the_configured_bounds(motor_params) -> None:
    assert (
        motor_params.motor.command_lower_bound
        <= hover_command(motor_params)
        <= motor_params.motor.command_upper_bound
    )


# ---------------------------------------------------------------------------
# M-10 / M-11 : the speed window, reported rather than hidden
# ---------------------------------------------------------------------------
def test_rotor_forces__command_inside_the_window__is_not_flagged(motor_params) -> None:
    forces = rotor_forces(hover_speeds(motor_params), motor_params)
    assert not forces.is_saturated
    assert not np.any(forces.above_omega_max)
    assert not np.any(forces.below_omega_min)


def test_rotor_forces__command_above_the_ceiling__is_flagged_not_clamped(motor_params) -> None:
    n = np.full(ROTOR_COUNT, (motor_params.motor.omega_max_radps * 1.5) ** 2)
    forces = rotor_forces(n, motor_params)
    assert bool(np.all(forces.above_omega_max))
    assert forces.is_saturated
    # The model must not quietly reduce the command: the thrust reported is what
    # the (out-of-range) command actually implies, so the caller sees the problem.
    assert forces.total_thrust_N > max_collective_thrust_N(motor_params)


def test_rotor_forces__command_below_the_floor__is_flagged(motor_params) -> None:
    mapping = synthetic_param_mapping()
    omega_min = 100.0
    mapping["motor"]["omega_min_radps"] = omega_min
    params = ParamLoader().from_mapping(mapping)
    n = np.full(ROTOR_COUNT, (omega_min / 2.0) ** 2)
    forces = rotor_forces(n, params)
    assert bool(np.all(forces.below_omega_min))
    assert forces.is_saturated


def test_saturate__inside_the_window__is_a_no_op(motor_params) -> None:
    n = hover_speeds(motor_params)
    result = saturate_rotor_speed_squared(n, motor_params)
    assert not result.was_limited
    assert np.allclose(result.clamped_radps2, n, rtol=0.0, atol=0.0)


def test_saturate__outside_the_window__clamps_and_reports() -> None:
    # The fixture has omega_min = 0, so a non-zero idle floor is set here to make
    # the lower-bound branch reachable.
    mapping = synthetic_param_mapping()
    mapping["motor"]["omega_min_radps"] = 100.0
    params = ParamLoader().from_mapping(mapping)
    below = params.motor.omega_min_radps**2 / 4.0
    above = params.motor.omega_max_radps**2 * 4.0
    n = np.array([below, above, below, above])
    result = saturate_rotor_speed_squared(n, params)
    assert result.was_limited
    assert bool(np.all(result.clamped_low[[0, 2]]))
    assert bool(np.all(result.clamped_high[[1, 3]]))
    assert result.clamped_radps2[0] == pytest.approx(params.motor.omega_min_radps**2)
    assert result.clamped_radps2[1] == pytest.approx(params.motor.omega_max_radps**2)


def test_saturate__clamped_command__never_yields_negative_thrust(motor_params) -> None:
    n = np.zeros(ROTOR_COUNT)
    result = saturate_rotor_speed_squared(n, motor_params)
    assert np.all(rotor_thrust_N(result.clamped_radps2, motor_params) >= 0.0)


# ---------------------------------------------------------------------------
# AS-4 / AS-5 : negative speed squared must be loud, never repaired
# ---------------------------------------------------------------------------
def test_rotor_forces__negative_speed_squared__raises_instead_of_clipping(motor_params) -> None:
    n = hover_speeds(motor_params)
    n[1] = -1.0
    with pytest.raises(MotorModelError):
        rotor_forces(n, motor_params)


def test_rotor_thrust__negative_speed_squared__raises(motor_params) -> None:
    with pytest.raises(MotorModelError):
        rotor_thrust_N(np.array([1.0, -1.0, 1.0, 1.0]), motor_params)


def test_saturate__negative_speed_squared__raises_instead_of_clipping(motor_params) -> None:
    # Even the saturation helper refuses to "fix" a negative command: silently
    # clipping it would conceal an allocator bug (AS-4).
    with pytest.raises(MotorModelError):
        saturate_rotor_speed_squared(np.array([1.0, -1.0, 1.0, 1.0]), motor_params)


def test_rotor_forces__wrong_rotor_count__raises(motor_params) -> None:
    with pytest.raises(MotorModelError):
        rotor_forces(np.ones(3), motor_params)


def test_rotor_forces__non_finite_command__raises(motor_params) -> None:
    with pytest.raises(MotorModelError):
        rotor_forces(np.array([1.0, np.nan, 1.0, 1.0]), motor_params)


# ---------------------------------------------------------------------------
# AS-1 : quasi-static, and the model carries no rotor-speed state
# ---------------------------------------------------------------------------
def test_motor_model__is_algebraic__repeat_calls_give_identical_results(motor_params) -> None:
    # No internal state and no lag (AS-1): the same command must give the same
    # output immediately, on every call, in any order.
    n = hover_speeds(motor_params)
    first = rotor_forces(n, motor_params)
    rotor_forces(np.ones(ROTOR_COUNT) * 1.0e5, motor_params)
    again = rotor_forces(n, motor_params)
    assert np.array_equal(first.thrust_N, again.thrust_N)
    assert first.total_yaw_torque_body_Nm == again.total_yaw_torque_body_Nm


def test_motor_model__exposes_no_rotor_speed_state() -> None:
    import core.motor.propeller as propeller

    # Formula M-17 (a first-order lag) is a future extension (E-02) and would force
    # the state to 13 + N; it must not appear in the Phase 2 implementation.
    source = Path(propeller.__file__).read_text(encoding="utf-8")
    assert "time_constant" not in source
