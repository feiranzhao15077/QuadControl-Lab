"""Physics tests for the quadrotor rigid-body dynamics.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
From ``docs/theory/rigid_body_dynamics.md``:

* D-1   inertia tensor I = [[Ixx, -Ixy, -Ixz], [-Ixy, Iyy, -Iyz], [-Ixz, -Iyz, Izz]]
* D-5   pdot = v
* D-6   vdot = (1/m) ( T R_wb[:,2] + m g_w + f_d )
* D-11  I omegadot + omega x (I omega) = tau_b
* D-12  omegadot = I^-1 ( tau_b - omega x I omega + tau_d )
* D-13  principal-axis expansion: omegadot_x = (tau_x + (Iyy - Izz) omega_y omega_z)/Ixx
* D-20  hover: T = m g
* S-01..S-04 hover equilibrium: every derivative is zero
* S-30  free fall: vdot = [0, 0, -g] with no rotation
* S-32  small-angle / single-axis degeneracy: the gyroscopic term vanishes
* S-40  with tau = 0 the *world-frame* angular momentum R_wb (I omega_b) is conserved
* M-13  R_wb[:,2] is z_b in the world frame, i.e. the thrust direction

All expectations are computed from the synthetic fixture parameters, never from
literals, so the tests stay valid if the fixture is retuned.
"""

from __future__ import annotations

import numpy as np
import pytest

from core.dynamics import (
    StateDerivative,
    hover_collective_thrust_N,
    inertia_tensor_body_kgm2,
    state_derivative,
)
from core.state import (
    QuadState,
    quaternion_derivative,
    quaternion_from_euler_zyx,
    rotation_from_quaternion,
    stationary_state,
)

pytestmark = pytest.mark.physics

RNG = np.random.default_rng(4242)
TIGHT = 1e-12


# ---------------------------------------------------------------------------
# Helpers: parameters come from the synthetic fixture, never from literals
# ---------------------------------------------------------------------------
def _params_mapping(*, mass_kg: float | None = None) -> dict:
    from tests.fixtures import synthetic_param_mapping

    mapping = synthetic_param_mapping()
    if mass_kg is not None:
        mapping["body"]["mass_kg"] = mass_kg
    return mapping


def _params(mapping: dict | None = None):
    from core.params import ParamLoader

    return ParamLoader().from_mapping(mapping if mapping is not None else _params_mapping())


def level_state(*, attitude: np.ndarray | None = None) -> QuadState:
    return QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=attitude if attitude is not None else np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )


def rk4_step_reference(
    state: QuadState, params, total_thrust_N: float, torque_body_Nm: np.ndarray, dt: float
) -> QuadState:
    """One RK4 step of the frozen state equation (test-local reference).

    Deliberately local: ``simulation/integrator/`` is out of Phase 2 scope, and the
    invariants below are properties of the *dynamics*, not of an integrator module.
    """

    def f(x: QuadState) -> np.ndarray:
        return state_derivative(
            state=x, params=params, total_thrust_N=total_thrust_N, torque_body_Nm=torque_body_Nm
        ).as_vector()

    k1 = f(state)
    k2 = f(QuadState.from_vector(state.as_vector() + 0.5 * dt * k1))
    k3 = f(QuadState.from_vector(state.as_vector() + 0.5 * dt * k2))
    k4 = f(QuadState.from_vector(state.as_vector() + dt * k3))
    stepped = QuadState.from_vector(state.as_vector() + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4))
    return stepped.normalised()


# ---------------------------------------------------------------------------
# D-1 : the inertia tensor
# ---------------------------------------------------------------------------
def test_inertia_tensor__principal_axis_parameters__is_diagonal() -> None:
    params = _params()
    tensor = inertia_tensor_body_kgm2(params)
    assert np.allclose(
        tensor,
        np.diag(
            [
                params.body.inertia_kgm2.Ixx,
                params.body.inertia_kgm2.Iyy,
                params.body.inertia_kgm2.Izz,
            ]
        ),
        atol=TIGHT,
    )


def test_inertia_tensor__products_of_inertia__enter_with_a_minus_sign() -> None:
    # D-1 defines I with NEGATIVE off-diagonal products. Getting this sign wrong is
    # invisible at zero products, so the test uses non-zero ones.
    mapping = _params_mapping()
    mapping["body"]["inertia_products_kgm2"] = {"Ixy": 0.002, "Ixz": 0.001, "Iyz": 0.0}
    params = _params(mapping)
    tensor = inertia_tensor_body_kgm2(params)
    assert tensor[0, 1] == pytest.approx(-0.002)
    assert tensor[0, 2] == pytest.approx(-0.001)
    assert tensor[1, 2] == pytest.approx(0.0)
    assert np.allclose(tensor, tensor.T, atol=TIGHT)


def test_inertia_tensor__fixture__is_symmetric_positive_definite() -> None:
    tensor = inertia_tensor_body_kgm2(_params())
    assert np.allclose(tensor, tensor.T, atol=TIGHT)
    assert np.all(np.linalg.eigvalsh(tensor) > 0.0)


# ---------------------------------------------------------------------------
# D-20 / S-01..S-04 : hover equilibrium
# ---------------------------------------------------------------------------
def test_hover_thrust__equals_weight() -> None:
    params = _params()
    assert hover_collective_thrust_N(params) == pytest.approx(
        params.body.mass_kg * params.environment.gravity_mps2
    )


def test_hover_equilibrium__level_attitude_at_hover_thrust__has_zero_derivative() -> None:
    params = _params()
    derivative = state_derivative(
        state=level_state(),
        params=params,
        total_thrust_N=hover_collective_thrust_N(params),
        torque_body_Nm=np.zeros(3),
    )
    assert np.allclose(derivative.as_vector(), 0.0, atol=1e-12)


def test_hover_equilibrium__stationary_state__stays_stationary_over_time() -> None:
    params = _params()
    state = stationary_state(altitude_m=5.0)
    for _ in range(500):
        state = rk4_step_reference(
            state, params, hover_collective_thrust_N(params), np.zeros(3), 1e-3
        )
    assert np.allclose(state.position_world_m, np.array([0.0, 0.0, 5.0]), atol=1e-6)
    assert np.allclose(state.velocity_world_mps, 0.0, atol=1e-6)
    assert np.allclose(state.angular_velocity_body_radps, 0.0, atol=1e-12)


def test_hover_equilibrium__too_little_thrust__accelerates_downwards() -> None:
    params = _params()
    derivative = state_derivative(
        state=level_state(),
        params=params,
        total_thrust_N=0.5 * hover_collective_thrust_N(params),
        torque_body_Nm=np.zeros(3),
    )
    assert derivative.velocity_dot_world_mps2[2] < 0.0
    assert derivative.velocity_dot_world_mps2[0] == pytest.approx(0.0, abs=1e-15)


# ---------------------------------------------------------------------------
# D-5 : position kinematics
# ---------------------------------------------------------------------------
def test_position_derivative__equals_velocity_regardless_of_forces() -> None:
    params = _params()
    state = QuadState(
        position_world_m=np.array([1.0, -2.0, 3.0]),
        velocity_world_mps=np.array([0.3, 0.4, -0.5]),
        attitude_wb=quaternion_from_euler_zyx(0.2, -0.1, 0.7),
        angular_velocity_body_radps=np.array([0.1, 0.2, 0.3]),
    )
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=1.234, torque_body_Nm=np.array([0.1, 0.2, 0.3])
    )
    assert np.allclose(derivative.position_dot_world_mps, state.velocity_world_mps, atol=TIGHT)


# ---------------------------------------------------------------------------
# D-6 / D-7 / M-13 : translational dynamics and the thrust direction
# ---------------------------------------------------------------------------
def test_thrust_direction__is_the_third_column_of_r_wb() -> None:
    params = _params()
    attitude = quaternion_from_euler_zyx(0.3, 0.4, -0.2)
    state = level_state(attitude=attitude)
    thrust = 7.5
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=thrust, torque_body_Nm=np.zeros(3)
    )
    expected = (thrust / params.body.mass_kg) * rotation_from_quaternion(attitude)[:, 2]
    expected[2] -= params.environment.gravity_mps2
    assert np.allclose(derivative.velocity_dot_world_mps2, expected, atol=1e-12)


def test_velocity_derivative__mass_scales_the_thrust_term_inversely() -> None:
    # Doubling the mass must halve the specific thrust force (no hardcoded mass).
    attitude = quaternion_from_euler_zyx(0.0, 0.0, 0.0)
    light = _params(_params_mapping(mass_kg=1.0))
    heavy = _params(_params_mapping(mass_kg=2.0))
    thrust = 20.0
    a_light = state_derivative(
        state=level_state(attitude=attitude),
        params=light,
        total_thrust_N=thrust,
        torque_body_Nm=np.zeros(3),
    ).velocity_dot_world_mps2
    a_heavy = state_derivative(
        state=level_state(attitude=attitude),
        params=heavy,
        total_thrust_N=thrust,
        torque_body_Nm=np.zeros(3),
    ).velocity_dot_world_mps2
    assert a_light[2] - a_heavy[2] == pytest.approx((thrust / 1.0) - (thrust / 2.0), rel=1e-12)


def test_gravity__enters_as_minus_g_on_the_up_axis() -> None:
    params = _params()
    derivative = state_derivative(
        state=level_state(), params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
    )
    assert derivative.velocity_dot_world_mps2[2] == pytest.approx(-params.environment.gravity_mps2)


# ---------------------------------------------------------------------------
# S-30 : free fall
# ---------------------------------------------------------------------------
def test_free_fall__zero_thrust_level_state__accelerates_at_minus_g() -> None:
    params = _params()
    derivative = state_derivative(
        state=level_state(), params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
    )
    assert np.allclose(
        derivative.velocity_dot_world_mps2,
        np.array([0.0, 0.0, -params.environment.gravity_mps2]),
        atol=TIGHT,
    )
    assert np.allclose(derivative.angular_velocity_dot_body_radps2, 0.0, atol=TIGHT)
    assert np.allclose(derivative.attitude_dot_wb_per_s, 0.0, atol=TIGHT)


def test_free_fall__trajectory__follows_the_analytic_parabola() -> None:
    params = _params()
    g = params.environment.gravity_mps2
    dt, duration = 1e-4, 0.5
    state = stationary_state(altitude_m=100.0)
    steps = int(duration / dt)
    for _ in range(steps):
        state = rk4_step_reference(state, params, 0.0, np.zeros(3), dt)
    elapsed = steps * dt
    assert state.position_world_m[2] == pytest.approx(100.0 - 0.5 * g * elapsed**2, rel=1e-9)
    assert state.velocity_world_mps[2] == pytest.approx(-g * elapsed, rel=1e-9)


# ---------------------------------------------------------------------------
# C-19 : attitude kinematics through the dynamics
# ---------------------------------------------------------------------------
def test_attitude_derivative__matches_the_frozen_kinematics() -> None:
    params = _params()
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=quaternion_from_euler_zyx(0.1, 0.2, 0.3),
        angular_velocity_body_radps=np.array([0.5, -0.25, 0.75]),
    )
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
    )
    assert np.allclose(
        derivative.attitude_dot_wb_per_s,
        quaternion_derivative(state.attitude_wb, state.angular_velocity_body_radps),
        atol=TIGHT,
    )


def test_attitude_derivative__uses_the_body_rate_not_the_world_rate() -> None:
    # C-19 requires omega_b. Feeding omega_w instead is the classic bug; the two
    # differ whenever the body is not level, so a tilted state exposes it.
    params = _params()
    attitude = quaternion_from_euler_zyx(0.4, -0.3, 0.2)
    omega_b = np.array([0.5, -0.25, 0.75])
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=attitude,
        angular_velocity_body_radps=omega_b,
    )
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
    )
    wrong = quaternion_derivative(attitude, rotation_from_quaternion(attitude) @ omega_b)
    assert not np.allclose(derivative.attitude_dot_wb_per_s, wrong, atol=1e-6)
    assert np.allclose(derivative.attitude_dot_wb_per_s, quaternion_derivative(attitude, omega_b))


# ---------------------------------------------------------------------------
# D-11 / D-12 / D-13 : rotational dynamics
# ---------------------------------------------------------------------------
def test_torque__single_body_axis__produces_acceleration_on_the_same_axis() -> None:
    params = _params()
    inertia = params.body.inertia_kgm2
    for axis, expected_inertia in enumerate((inertia.Ixx, inertia.Iyy, inertia.Izz)):
        torque = np.zeros(3)
        torque[axis] = 0.05
        derivative = state_derivative(
            state=level_state(), params=params, total_thrust_N=0.0, torque_body_Nm=torque
        )
        expected = np.zeros(3)
        expected[axis] = 0.05 / expected_inertia
        assert np.allclose(derivative.angular_velocity_dot_body_radps2, expected, atol=1e-15)


def test_gyroscopic_term__single_axis_spin__vanishes() -> None:
    # D-13: the coupling term is proportional to a product of two different rates.
    params = _params()
    for axis in range(3):
        omega = np.zeros(3)
        omega[axis] = 3.0
        state = QuadState(
            position_world_m=np.zeros(3),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            angular_velocity_body_radps=omega,
        )
        derivative = state_derivative(
            state=state, params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
        )
        assert np.allclose(derivative.angular_velocity_dot_body_radps2, 0.0, atol=1e-15)


def test_gyroscopic_term__two_axis_spin__couples_into_the_third_axis() -> None:
    params = _params()
    inertia = params.body.inertia_kgm2
    omega = np.array([0.0, 1.0, 2.0])
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=omega,
    )
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=0.0, torque_body_Nm=np.zeros(3)
    )
    # D-13a: omegadot_x = (Iyy - Izz) omega_y omega_z / Ixx
    expected_x = (inertia.Iyy - inertia.Izz) * omega[1] * omega[2] / inertia.Ixx
    assert derivative.angular_velocity_dot_body_radps2[0] == pytest.approx(expected_x, rel=1e-12)
    assert derivative.angular_velocity_dot_body_radps2[1] == pytest.approx(0.0, abs=1e-18)
    assert derivative.angular_velocity_dot_body_radps2[2] == pytest.approx(0.0, abs=1e-18)


def test_rotational_dynamics__matches_the_euler_equation_form() -> None:
    # Independent check of D-12 written as I omega_dot = tau - omega x (I omega).
    params = _params()
    tensor = inertia_tensor_body_kgm2(params)
    omega = np.array([0.7, -1.3, 0.4])
    torque = np.array([0.02, -0.01, 0.03])
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=omega,
    )
    derivative = state_derivative(
        state=state, params=params, total_thrust_N=0.0, torque_body_Nm=torque
    )
    residual = tensor @ derivative.angular_velocity_dot_body_radps2 - (
        torque - np.cross(omega, tensor @ omega)
    )
    assert np.allclose(residual, 0.0, atol=1e-15)


# ---------------------------------------------------------------------------
# S-40 : free rotation conserves world-frame angular momentum
# ---------------------------------------------------------------------------
def test_angular_momentum__torque_free_rotation__is_conserved_in_the_world_frame() -> None:
    params = _params()
    tensor = inertia_tensor_body_kgm2(params)
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.array([1.5, -0.8, 0.4]),
    )
    initial = rotation_from_quaternion(state.attitude_wb) @ (
        tensor @ state.angular_velocity_body_radps
    )
    dt = 1e-4
    for _ in range(20000):
        state = rk4_step_reference(state, params, 0.0, np.zeros(3), dt)
    final = rotation_from_quaternion(state.attitude_wb) @ (
        tensor @ state.angular_velocity_body_radps
    )
    assert np.allclose(final, initial, rtol=1e-8, atol=1e-8)


def test_angular_momentum__torque_free_rotation__conserves_rotational_energy() -> None:
    params = _params()
    tensor = inertia_tensor_body_kgm2(params)
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.array([1.2, 0.5, -0.9]),
    )

    def rotational_energy(candidate: QuadState) -> float:
        omega = candidate.angular_velocity_body_radps
        return 0.5 * omega @ tensor @ omega

    initial = rotational_energy(state)
    dt = 1e-4
    for _ in range(20000):
        state = rk4_step_reference(state, params, 0.0, np.zeros(3), dt)
    assert rotational_energy(state) == pytest.approx(initial, rel=1e-7)


# ---------------------------------------------------------------------------
# Disturbance inputs
# ---------------------------------------------------------------------------
def test_disturbance_force__is_added_to_the_world_acceleration() -> None:
    params = _params()
    disturbance = np.array([0.5, -0.25, 0.75])
    derivative = state_derivative(
        state=level_state(),
        params=params,
        total_thrust_N=0.0,
        torque_body_Nm=np.zeros(3),
        force_dist_world_N=disturbance,
    )
    assert np.allclose(
        derivative.velocity_dot_world_mps2,
        disturbance / params.body.mass_kg + np.array([0.0, 0.0, -params.environment.gravity_mps2]),
        atol=TIGHT,
    )


def test_disturbance_torque__is_added_to_the_body_torque() -> None:
    params = _params()
    disturbance = np.array([0.01, -0.02, 0.03])
    derivative = state_derivative(
        state=level_state(),
        params=params,
        total_thrust_N=0.0,
        torque_body_Nm=np.zeros(3),
        torque_dist_body_Nm=disturbance,
    )
    inertia = params.body.inertia_kgm2
    assert derivative.angular_velocity_dot_body_radps2[0] == pytest.approx(
        disturbance[0] / inertia.Ixx
    )


# ---------------------------------------------------------------------------
# Derivative container
# ---------------------------------------------------------------------------
def test_state_derivative__as_vector__has_the_frozen_13_component_order() -> None:
    derivative = StateDerivative(
        position_dot_world_mps=np.arange(3.0),
        velocity_dot_world_mps2=np.arange(3.0) + 10.0,
        attitude_dot_wb_per_s=np.arange(4.0) + 20.0,
        angular_velocity_dot_body_radps2=np.arange(3.0) + 30.0,
    )
    vector = derivative.as_vector()
    assert vector.shape == (13,)
    assert np.allclose(vector[0:3], np.arange(3.0))
    assert np.allclose(vector[6:10], np.arange(4.0) + 20.0)
