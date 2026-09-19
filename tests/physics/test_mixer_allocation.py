"""Physics tests for control allocation.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
From ``docs/theory/mixer_model.md``:

* X-3/X-4   rotor positions ``r_i = a[+-1,+-1,z_off]``, ``a = L/sqrt(2)``, ``|r_i| = L``
* X-6/X-7   ``w = A n``, linear in ``n = omega^2``
* X-8/X-9   ``A = D M``
* X-10/X-11 ``M M^T = 4I`` (so ``M^-1 = M^T/4``) and ``det(A) != 0``
* X-12/X-14 the analytic inverse, component by component
* X-15/X-16 hover allocation
* X-17..X-19 the feasible box and the realisability criterion
* X-20..X-24 the SA-3 policy: ``alpha_lo``, ``alpha_hi``, ``alpha*``

and the validation entries S-21, S-22, S-33, S-34, S-35, S-42 from
``docs/validation_plan.md``, plus the final feasibility ruling (N-8 / D-024):

* S-42  ``allocate`` and ``wrench_from_rotor_speed_squared`` are mutually inverse
* S-21  pure roll / pitch / yaw requests do not leak into the other channels
* S-33  upper-bound violations are scaled back; unrepairable lower-bound
        violations return an ``AllocationFailure`` (never a clip)
* S-34  ``alpha*`` lies in ``[alpha_lo, alpha_hi]``, keeps the wrench direction and
        equals 1 exactly when the request is realisable
* S-35  the four mandatory fields are present and correct, and FB-1..FB-4 hold:
        no clipping, no partial fix, no silent downgrade, no changed request
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from core.mixer import (
    AllocationFailure,
    AllocationFailureReason,
    AllocationResult,
    Wrench,
    allocate,
    arm_projection_m,
    inverse_mixing_matrix,
    is_wrench_realisable,
    mixing_matrix,
    rotor_azimuths_rad,
    rotor_positions_body_m,
    rotor_x_body_m,
    rotor_y_body_m,
    wrench_from_rotor_speed_squared,
)
from core.motor import (
    collective_thrust_N,
    hover_rotor_speed_squared_radps2,
    max_collective_thrust_N,
    rotor_forces,
    rotor_spin_signs,
)
from core.params import ParamLoader
from tests.fixtures import (
    SYNTHETIC_GRAVITY_MPS2,
    SYNTHETIC_MASS_KG,
    synthetic_param_mapping,
)

pytestmark = pytest.mark.physics

ROTOR_COUNT = 4

#: A wrench that is comfortably inside the feasible box for the synthetic fixture.
BENIGN = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.zeros(3))


@pytest.fixture
def params():
    return ParamLoader().from_mapping(synthetic_param_mapping())


def params_with(**overrides):
    mapping = synthetic_param_mapping()
    for key, value in overrides.items():
        section, _, field = key.partition("__")
        mapping[section][field] = value
    return ParamLoader().from_mapping(mapping)


def params_with_speed_window(omega_min_radps: float, omega_max_radps: float):
    """A *self-consistent* parameter set with the requested speed window.

    Changing ``omega_min``/``omega_max`` alone would make the vehicle unable to
    hover, and parameter check V11 (formula M-15) correctly rejects that. So ``kT``
    is recomputed to place hover at the middle of the window, and ``kQ`` is chosen
    to keep ``kQ/kT = 0.1 m`` inside the V11 plausibility range.
    """
    hover = 0.5 * (omega_min_radps + omega_max_radps)
    kt = SYNTHETIC_MASS_KG * SYNTHETIC_GRAVITY_MPS2 / (ROTOR_COUNT * hover**2)
    mapping = synthetic_param_mapping()
    mapping["motor"]["thrust_coefficient_kT_N_per_radps2"] = kt
    mapping["motor"]["torque_coefficient_kQ_Nm_per_radps2"] = 0.1 * kt
    mapping["motor"]["omega_min_radps"] = omega_min_radps
    mapping["motor"]["omega_max_radps"] = omega_max_radps
    return ParamLoader().from_mapping(mapping)


def wrench_for_target_allocation(params, target_n: np.ndarray) -> Wrench:
    """Invert the forward map to obtain a request whose raw allocation is ``target_n``.

    Building a counterexample the other way round (guess a wrench, hope it lands on
    the interesting branch) is fragile; this makes the branch under test explicit.
    """
    return Wrench.from_vector(mixing_matrix(params) @ np.asarray(target_n, dtype=float))


def hover_wrench(params) -> Wrench:
    return Wrench(
        total_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        torque_body_Nm=np.zeros(3),
    )


# ---------------------------------------------------------------------------
# X-3 / X-4 : geometry
# ---------------------------------------------------------------------------
def test_geometry__arm_projection__is_arm_length_over_root_two(params) -> None:
    assert arm_projection_m(params) == pytest.approx(params.frame.arm_length_m / np.sqrt(2.0))


def test_geometry__rotor_positions__lie_on_a_circle_of_radius_arm_length(params) -> None:
    positions = rotor_positions_body_m(params)
    assert positions.shape == (ROTOR_COUNT, 3)
    for position in positions:
        assert np.linalg.norm(position[:2]) == pytest.approx(params.frame.arm_length_m)


def test_geometry__rotor_positions__match_the_frozen_x_corners(params) -> None:
    a = arm_projection_m(params)
    expected = np.array(
        [
            [+a, -a, 0.0],  # 0 front-right
            [+a, +a, 0.0],  # 1 front-left
            [-a, +a, 0.0],  # 2 rear-left
            [-a, -a, 0.0],  # 3 rear-right
        ]
    )
    assert np.allclose(rotor_positions_body_m(params), expected, atol=1e-15)


def test_geometry__azimuths__are_numbered_counter_clockwise_from_above(params) -> None:
    azimuths = np.degrees(rotor_azimuths_rad(params))
    assert np.allclose(azimuths, [-45.0, 45.0, 135.0, -135.0], atol=1e-12)


def test_geometry__left_side_rotors__have_positive_y_body(params) -> None:
    # Body FLU: y_b points LEFT, so "left" rotors must have y_i > 0.
    y_body = rotor_y_body_m(params)
    assert y_body[1] > 0.0 and y_body[2] > 0.0
    assert y_body[0] < 0.0 and y_body[3] < 0.0


def test_geometry__front_rotors__have_positive_x_body(params) -> None:
    x_body = rotor_x_body_m(params)
    assert x_body[0] > 0.0 and x_body[1] > 0.0
    assert x_body[2] < 0.0 and x_body[3] < 0.0


def test_geometry__plane_offset__does_not_change_the_in_plane_positions() -> None:
    shifted = params_with(frame__rotor_plane_offset_body_m=0.01)
    assert np.allclose(
        rotor_positions_body_m(shifted)[:, :2],
        rotor_positions_body_m(params_with())[:, :2],
        atol=1e-15,
    )
    assert np.allclose(rotor_positions_body_m(shifted)[:, 2], 0.01)


# ---------------------------------------------------------------------------
# X-7 / X-8 / X-9 : the allocation matrix
# ---------------------------------------------------------------------------
def test_mixing_matrix__collective_row__is_kT_times_ones(params) -> None:
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    assert np.allclose(mixing_matrix(params)[0], kt * np.ones(ROTOR_COUNT), rtol=1e-15)


def test_mixing_matrix__roll_row__is_kT_times_the_left_offsets(params) -> None:
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    assert np.allclose(mixing_matrix(params)[1], kt * rotor_y_body_m(params), rtol=1e-15)


def test_mixing_matrix__pitch_row__is_minus_kT_times_the_forward_offsets(params) -> None:
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    assert np.allclose(mixing_matrix(params)[2], -kt * rotor_x_body_m(params), rtol=1e-15)


def test_mixing_matrix__yaw_row__is_minus_kQ_times_the_spin_signs(params) -> None:
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    assert np.allclose(mixing_matrix(params)[3], -kq * rotor_spin_signs(params), rtol=1e-15)


def test_mixing_matrix__matches_the_explicit_frozen_form(params) -> None:
    # The literal matrix printed in mixer_model.md §3.2, with a = L/sqrt(2).
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    a = arm_projection_m(params)
    expected = np.array(
        [
            [kt, kt, kt, kt],
            [-kt * a, kt * a, kt * a, -kt * a],
            [-kt * a, -kt * a, kt * a, kt * a],
            [kq, -kq, kq, -kq],
        ]
    )
    assert np.allclose(mixing_matrix(params), expected, atol=1e-18)


def test_mixing_matrix__structural_split__is_a_equals_d_times_m(params) -> None:
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    a = arm_projection_m(params)
    structural = np.array(
        [
            [1.0, 1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0, -1.0],
            [-1.0, -1.0, 1.0, 1.0],
            [1.0, -1.0, 1.0, -1.0],
        ]
    )
    scaling = np.diag([kt, kt * a, kt * a, kq])
    assert np.allclose(mixing_matrix(params), scaling @ structural, atol=1e-20)


def test_mixing_matrix__structural_part__satisfies_m_m_transpose_equals_4i(params) -> None:
    # X-10: this is what makes A^-1 a closed form rather than a solve.
    a = arm_projection_m(params)
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    scaling_inverse = np.diag([1.0 / kt, 1.0 / (kt * a), 1.0 / (kt * a), 1.0 / kq])
    structural = scaling_inverse @ mixing_matrix(params)
    assert np.allclose(structural @ structural.T, 4.0 * np.eye(4), atol=1e-15)


def test_mixing_matrix__is_full_rank(params) -> None:
    assert np.linalg.matrix_rank(mixing_matrix(params)) == 4
    assert abs(np.linalg.det(mixing_matrix(params))) > 0.0


# ---------------------------------------------------------------------------
# X-12 / X-14 : the analytic inverse
# ---------------------------------------------------------------------------
def test_inverse_mixing_matrix__inverts_the_matrix(params) -> None:
    assert np.allclose(mixing_matrix(params) @ inverse_mixing_matrix(params), np.eye(4), atol=1e-12)


def test_inverse_mixing_matrix__matches_the_per_rotor_closed_form(params) -> None:
    # X-14: n0 = (v1 -+ v2 -+ v3 +- v4)/4 with v = D^-1 w.
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    a = arm_projection_m(params)
    for wrench in (
        hover_wrench(params),
        Wrench(12.0, np.array([0.2, -0.1, 0.05])),
        Wrench(7.0, np.array([-0.3, 0.25, -0.02])),
    ):
        v = np.array(
            [
                wrench.total_thrust_N / kt,
                wrench.torque_body_Nm[0] / (kt * a),
                wrench.torque_body_Nm[1] / (kt * a),
                wrench.torque_body_Nm[2] / kq,
            ]
        )
        expected = np.array(
            [
                (v[0] - v[1] - v[2] + v[3]) / 4.0,
                (v[0] + v[1] - v[2] - v[3]) / 4.0,
                (v[0] + v[1] + v[2] + v[3]) / 4.0,
                (v[0] - v[1] + v[2] - v[3]) / 4.0,
            ]
        )
        assert np.allclose(inverse_mixing_matrix(params) @ wrench.as_vector(), expected, rtol=1e-12)


# ---------------------------------------------------------------------------
# X-15 / X-16 : hover
# ---------------------------------------------------------------------------
def test_hover_wrench__allocates_equal_rotor_speeds(params) -> None:
    result = allocate(requested_wrench=hover_wrench(params), params=params)
    assert isinstance(result, AllocationResult)
    assert result.status == "exact"
    n = result.rotor_speed_squared_radps2
    assert np.allclose(n, n[0], rtol=1e-12)
    assert n[0] == pytest.approx(hover_rotor_speed_squared_radps2(params), rel=1e-12)


def test_hover_wrench__allocation_reproduces_the_requested_wrench(params) -> None:
    requested = hover_wrench(params)
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    assert np.allclose(
        result.achieved_wrench.as_vector(), requested.as_vector(), rtol=1e-12, atol=1e-15
    )


# ---------------------------------------------------------------------------
# S-42 : the allocator and the forward map are inverse to each other
# ---------------------------------------------------------------------------
def test_s42__wrench_to_command_to_wrench__round_trips() -> None:
    params = params_with()
    rng = np.random.default_rng(99)
    for _ in range(500):
        requested = Wrench(
            total_thrust_N=float(rng.uniform(4.0, 40.0)),
            torque_body_Nm=rng.uniform(-0.15, 0.15, size=3),
        )
        result = allocate(requested_wrench=requested, params=params)
        if not isinstance(result, AllocationResult):
            continue
        if result.was_scaled:
            continue
        recovered = wrench_from_rotor_speed_squared(result.rotor_speed_squared_radps2, params)
        assert np.allclose(recovered.as_vector(), requested.as_vector(), rtol=1e-9, atol=1e-12)


def test_s42__forward_map__agrees_with_the_motor_model(params) -> None:
    # The thrust row of A must equal kT * sum n (M-5), and the yaw row must equal
    # the drag reaction of M-6: two independent implementations of the same physics.
    n = np.array([1.2e5, 1.3e5, 1.1e5, 1.4e5])
    forward = wrench_from_rotor_speed_squared(n, params)
    forces = rotor_forces(n, params)
    assert forward.total_thrust_N == pytest.approx(collective_thrust_N(n, params), rel=1e-12)
    assert forward.total_thrust_N == pytest.approx(forces.total_thrust_N, rel=1e-12)
    assert forward.torque_body_Nm[2] == pytest.approx(forces.total_yaw_torque_body_Nm, rel=1e-12)


# ---------------------------------------------------------------------------
# S-21 / S-22 : channel decoupling
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_s21__single_channel_request__does_not_leak_into_other_channels(axis: int) -> None:
    params = params_with()
    torque = np.zeros(3)
    torque[axis] = 0.05
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=torque)
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    leak = result.achieved_wrench.as_vector() - requested.as_vector()
    assert np.allclose(leak, 0.0, atol=1e-12)


def test_s21__pure_roll_request__raises_the_left_side_thrust(params) -> None:
    # +tau_x means "right wing down", which requires MORE thrust on the left
    # (rotors 1 and 2 have y_i > 0), per formula D-16a.
    params = params_with()
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([0.05, 0.0, 0.0]))
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    n = result.rotor_speed_squared_radps2
    assert n[1] > n[0] and n[2] > n[3]


def test_s21__positive_pitch_request__raises_the_rear_thrust(params) -> None:
    # +tau_y means "nose down", which requires MORE thrust at the rear (rotors 2, 3).
    params = params_with()
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([0.0, 0.05, 0.0]))
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    n = result.rotor_speed_squared_radps2
    assert n[2] > n[0] and n[3] > n[1]


def test_s21__positive_yaw_request__speeds_up_the_counter_clockwise_pair(params) -> None:
    params = params_with()
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([0.0, 0.0, 0.01]))
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    n = result.rotor_speed_squared_radps2
    assert n[0] > n[1] and n[2] > n[3]


def test_s22__diagonal_rotors__respond_identically_to_a_pure_thrust_request(params) -> None:
    params = params_with()
    result = allocate(requested_wrench=hover_wrench(params), params=params)
    assert isinstance(result, AllocationResult)
    n = result.rotor_speed_squared_radps2
    assert n[0] == pytest.approx(n[2], rel=1e-12)
    assert n[1] == pytest.approx(n[3], rel=1e-12)


# ---------------------------------------------------------------------------
# X-17 / X-19 : realisability
# ---------------------------------------------------------------------------
def test_realisability__hover__is_realisable(params) -> None:
    assert is_wrench_realisable(hover_wrench(params), params)


def test_realisability__beyond_the_thrust_ceiling__is_not_realisable(params) -> None:
    too_much = Wrench(
        total_thrust_N=4.0 * max_collective_thrust_N(params), torque_body_Nm=np.zeros(3)
    )
    assert not is_wrench_realisable(too_much, params)


def test_allocate__small_request__returns_an_exact_result(params) -> None:
    result = allocate(requested_wrench=BENIGN, params=params)
    assert isinstance(result, AllocationResult)
    assert result.status == "exact"
    assert result.alpha == 1.0
    assert not result.was_scaled
    assert result.violation_index == ()


# ---------------------------------------------------------------------------
# S-34 : the SA-3 scale factor
# ---------------------------------------------------------------------------
def test_s34__upper_bound_violation__is_scaled_back_into_the_box(params) -> None:
    # Rule (a): only the ceiling is exceeded, and here it is repairable because
    # omega_min = 0 (property P-1, case 1). Target: two rotors 1.5x over the ceiling.
    ceiling = params.motor.omega_max_radps**2
    floor = params.motor.omega_min_radps**2
    requested = wrench_for_target_allocation(
        params, np.array([floor, 1.5 * ceiling, 1.5 * ceiling, floor])
    )
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    assert result.status == "scaled"
    assert result.alpha < 1.0
    assert np.all(result.rotor_speed_squared_radps2 <= ceiling * (1.0 + 1e-12))
    assert np.all(result.rotor_speed_squared_radps2 >= floor * (1.0 - 1e-12))


def test_s34__scaled_result__keeps_the_wrench_direction(params) -> None:
    # FP-1: proportional scaling must preserve each channel's ratio, i.e. the
    # achieved wrench is exactly alpha times the request.
    ceiling = params.motor.omega_max_radps**2
    floor = params.motor.omega_min_radps**2
    requested = wrench_for_target_allocation(
        params, np.array([floor, 1.5 * ceiling, 1.5 * ceiling, floor])
    )
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    assert np.allclose(
        result.achieved_wrench.as_vector(),
        result.alpha * requested.as_vector(),
        rtol=1e-10,
        atol=1e-15,
    )


def test_s34__output__is_exactly_alpha_times_the_raw_allocation(params) -> None:
    ceiling = params.motor.omega_max_radps**2
    floor = params.motor.omega_min_radps**2
    requested = wrench_for_target_allocation(
        params, np.array([floor, 1.5 * ceiling, 1.5 * ceiling, floor])
    )
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    assert np.allclose(
        result.rotor_speed_squared_radps2,
        result.alpha * result.raw_allocation_n0,
        rtol=1e-12,
    )


def test_s34__alpha_equals_one__exactly_when_the_request_is_realisable(params) -> None:
    for total in (2.0, 4.0, 9.80665, 20.0, 25.0):
        requested = Wrench(total_thrust_N=total, torque_body_Nm=np.zeros(3))
        result = allocate(requested_wrench=requested, params=params)
        assert isinstance(result, AllocationResult)
        realisable = is_wrench_realisable(requested, params)
        assert (result.alpha == 1.0) == bool(realisable)


def test_s34__scaling_up__is_used_to_reach_a_positive_idle_floor() -> None:
    # Rule (b) repairable branch: with an idle floor, a request whose rotors all sit
    # below the floor has a feasible interval entirely above 1, so SA-3 scales UP.
    params = params_with_speed_window(200.0, 1000.0)
    floor = params.motor.omega_min_radps**2
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    requested = Wrench(
        total_thrust_N=float(ROTOR_COUNT * kt * (floor / 4.0)), torque_body_Nm=np.zeros(3)
    )
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationResult)
    assert result.alpha > 1.0
    assert np.all(result.rotor_speed_squared_radps2 >= floor * (1.0 - 1e-12))


# ---------------------------------------------------------------------------
# S-33 / S-35 : failure reporting
# ---------------------------------------------------------------------------
def test_s33__large_roll_request__returns_a_negative_component_failure(params) -> None:
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([50.0, 0.0, 0.0]))
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationFailure)
    assert result.failure_reason is AllocationFailureReason.NEGATIVE_COMPONENT


def test_s35__failure__carries_all_four_mandatory_fields(params) -> None:
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([50.0, 0.0, 0.0]))
    failure = allocate(requested_wrench=requested, params=params)
    assert isinstance(failure, AllocationFailure)
    assert failure.requested_wrench == requested
    assert failure.raw_allocation_n0.shape == (ROTOR_COUNT,)
    assert len(failure.violation_index) > 0
    assert isinstance(failure.failure_reason, AllocationFailureReason)


def test_s35__failure__violation_index_points_at_the_offending_components(params) -> None:
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([50.0, 0.0, 0.0]))
    failure = allocate(requested_wrench=requested, params=params)
    assert isinstance(failure, AllocationFailure)
    for index in failure.violation_index:
        assert failure.raw_allocation_n0[index] < 0.0
    assert set(failure.violation_index) == set(np.flatnonzero(failure.raw_allocation_n0 < 0.0))


def test_s35__failure__raw_allocation__is_the_unscaled_inverse(params) -> None:
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([50.0, 0.0, 0.0]))
    failure = allocate(requested_wrench=requested, params=params)
    assert isinstance(failure, AllocationFailure)
    assert np.allclose(
        failure.raw_allocation_n0,
        inverse_mixing_matrix(params) @ requested.as_vector(),
        rtol=1e-12,
    )


def test_s35__fb1__failure_carries_no_rotor_command() -> None:
    # FB-1/FB-2: with no command field there is nothing a caller could clip or use.
    field_names = {field.name for field in dataclasses.fields(AllocationFailure)}
    assert "rotor_speed_squared_radps2" not in field_names
    assert not hasattr(
        AllocationFailure(
            requested_wrench=BENIGN,
            raw_allocation_n0=np.zeros(4),
            violation_index=(),
            failure_reason=AllocationFailureReason.NEGATIVE_COMPONENT,
        ),
        "rotor_speed_squared_radps2",
    )


def test_s35__fb4__failure_does_not_modify_the_requested_wrench(params) -> None:
    requested = Wrench(total_thrust_N=9.80665, torque_body_Nm=np.array([50.0, 0.0, 0.0]))
    failure = allocate(requested_wrench=requested, params=params)
    assert isinstance(failure, AllocationFailure)
    assert np.array_equal(failure.requested_wrench.as_vector(), requested.as_vector())


def test_s33__zero_component_with_idle_floor__returns_the_dedicated_reason() -> None:
    params = params_with(motor__omega_min_radps=100.0)
    # Choose a thrust so that exactly half the rotors land on zero.
    n_hover = hover_rotor_speed_squared_radps2(params)
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    a = arm_projection_m(params)
    # tau_x = kT a (n1 + n2 - n0 - n3): pick it so rotors 0 and 3 want n = 0.
    torque_x = kt * a * (n_hover + n_hover - 0.0 - 0.0)
    requested = Wrench(
        total_thrust_N=float(kt * (0.0 + n_hover + n_hover + 0.0)),
        torque_body_Nm=np.array([torque_x, 0.0, 0.0]),
    )
    failure = allocate(requested_wrench=requested, params=params)
    assert isinstance(failure, AllocationFailure)
    assert failure.failure_reason is AllocationFailureReason.ZERO_COMPONENT_BELOW_IDLE_FLOOR
    assert set(failure.violation_index) == {0, 3}


def test_s33__empty_scaling_interval__is_reported() -> None:
    # The P-1 counterexample from mixer_model.md §6.4.5: an UPPER-bound-only
    # violation that still cannot be repaired, because scaling down would push the
    # rotors sitting exactly at the idle floor below it.
    params = params_with_speed_window(10.0, 20.0)
    floor = params.motor.omega_min_radps**2
    ceiling = params.motor.omega_max_radps**2
    # Three rotors exactly at the floor, one far above the ceiling.
    requested = wrench_for_target_allocation(params, np.array([floor, floor, floor, 4.0 * ceiling]))
    result = allocate(requested_wrench=requested, params=params)
    assert isinstance(result, AllocationFailure)
    assert result.failure_reason is AllocationFailureReason.EMPTY_SCALING_INTERVAL
    # Confirm the premise: every component is at or above the floor (up to the
    # documented comparison tolerance), so this really is an upper-bound-only
    # violation that scaling cannot repair.
    assert np.all(result.raw_allocation_n0 >= floor * (1.0 - 1e-9))
    assert np.any(result.raw_allocation_n0 > ceiling)


def test_allocate__success_output__satisfies_the_box_exactly(params) -> None:
    # The allocator's contract is n in [omega_min^2, omega_max^2] (X-17). Round-off
    # must not leave a residue outside it, because core.motor rejects a negative n.
    ceiling = params.motor.omega_max_radps**2
    floor = params.motor.omega_min_radps**2
    for target in (
        np.array([floor, 1.5 * ceiling, 1.5 * ceiling, floor]),
        np.array([0.0, ceiling, ceiling, 0.0]),
        np.array([floor, floor, floor, floor]),
    ):
        requested = wrench_for_target_allocation(params, target)
        result = allocate(requested_wrench=requested, params=params)
        assert isinstance(result, AllocationResult)
        assert np.all(result.rotor_speed_squared_radps2 >= floor)
        assert np.all(result.rotor_speed_squared_radps2 <= ceiling)


def test_allocate__success_output__is_accepted_by_the_motor_model(params) -> None:
    # Cross-module contract: whatever the allocator accepts, the motor model must be
    # able to consume. A residual negative component would raise MotorModelError.
    from core.motor import rotor_forces

    target = np.array(
        [0.0, 1.5 * params.motor.omega_max_radps**2, 1.5 * params.motor.omega_max_radps**2, 0.0]
    )
    result = allocate(requested_wrench=wrench_for_target_allocation(params, target), params=params)
    assert isinstance(result, AllocationResult)
    forces = rotor_forces(result.rotor_speed_squared_radps2, params)
    assert forces.total_thrust_N > 0.0
    assert not forces.is_saturated


def test_s33__motor_saturation__is_a_no_op_on_a_successful_allocation(params) -> None:
    # The allocator's contract already guarantees n in [omega_min^2, omega_max^2],
    # so the actuator limit must never bite on its output.
    from core.motor import saturate_rotor_speed_squared

    result = allocate(requested_wrench=BENIGN, params=params)
    assert isinstance(result, AllocationResult)
    saturation = saturate_rotor_speed_squared(result.rotor_speed_squared_radps2, params)
    assert not saturation.was_limited


def test_allocate__return_type__is_never_a_bare_array(params) -> None:
    for requested in (
        BENIGN,
        hover_wrench(params),
        Wrench(9.80665, np.array([0.35, 0.0, 0.0])),
        Wrench(9.80665, np.array([50.0, 0.0, 0.0])),
    ):
        outcome = allocate(requested_wrench=requested, params=params)
        assert isinstance(outcome, AllocationResult | AllocationFailure)


def test_allocate__zero_thrust_request__returns_a_landed_vehicle_consistently(params) -> None:
    landed = Wrench(total_thrust_N=0.0, torque_body_Nm=np.zeros(3))
    result = allocate(requested_wrench=landed, params=params)
    assert isinstance(result, AllocationResult)
    assert np.allclose(result.rotor_speed_squared_radps2, 0.0, atol=0.0)
