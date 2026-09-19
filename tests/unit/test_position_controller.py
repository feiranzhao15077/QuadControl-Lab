"""The outer loop: altitude and position controllers (Phase 4-5).

Anchored to the frozen designs:

* ``docs/control/phase4_outer_loop_design.md`` (D-057) - errors, gains, force vector,
  tilt bound, Gram-Schmidt attitude reference, parallel degeneracy;
* ``docs/control/phase4_outer_controller_design.md`` (D-058) - state, ordering,
  conditional integration, zero-thrust rule, the consistency proof;
* ``docs/control/phase4_parameter_assembly_design.md`` (D-059) - units.

The baseline config is used rather than invented numbers, so these tests also assert that
the landed parameter values are self-consistent (Phase 4-4 / D-060).
"""

from __future__ import annotations

import ast
import math

import numpy as np
import pytest

from controllers.position import (
    AltitudeController,
    CompositionConfig,
    HorizontalChannelConfig,
    PositionController,
    VerticalChannel,
    VerticalChannelConfig,
    build_reference_rotation,
    compose_force_vector,
    quaternion_from_matrix,
    reference_attitude_quaternion,
)
from controllers.reference import (
    AltitudeReference,
    AttitudeReference,
    ControlSaturationFlag,
    OuterLoopCommand,
    PositionReference,
)
from core.params import load_params
from core.state import QuadState

pytestmark = pytest.mark.unit

CONFIG = __import__("pathlib").Path(__file__).resolve().parents[2] / "configs" / "quad_params.yaml"


@pytest.fixture(scope="module")
def params():
    return load_params(CONFIG)


@pytest.fixture(scope="module")
def composition(params) -> CompositionConfig:
    return CompositionConfig(
        mass_kg=params.body.mass_kg,
        gravity_mps2=params.environment.gravity_mps2,
        theta_max_rad=params.control.attitude.max_tilt_rad,
    )


@pytest.fixture(scope="module")
def vertical_config(params) -> VerticalChannelConfig:
    altitude = params.control.altitude
    assert altitude is not None
    return VerticalChannelConfig(
        kp=altitude.kp_altitude,
        kd=altitude.kd_altitude,
        ratio_ki=altitude.ratio_ki_altitude,
        a_max_up_mps2=altitude.a_max_up_mps2,
        ratio_max_down=altitude.ratio_max_down_altitude,
        integral_limit_m_s=altitude.integral_limit_altitude_m,
    )


@pytest.fixture(scope="module")
def horizontal_config(params) -> HorizontalChannelConfig:
    position = params.control.position
    assert position is not None
    return HorizontalChannelConfig(
        kp=position.kp_position,
        kd=position.kd_position,
        ratio_ki=position.ratio_ki_position,
        integral_limit_m_s=position.integral_limit_position_m,
    )


def make_altitude(params, composition, vertical_config) -> AltitudeController:
    return AltitudeController(
        config=vertical_config,
        composition=composition,
        dt_s=0.01,
        max_thrust_N=params.control.limits.max_thrust_N,
    )


def make_position(params, composition, vertical_config, horizontal_config) -> PositionController:
    return PositionController(
        vertical_config=vertical_config,
        horizontal_config=horizontal_config,
        composition=composition,
        dt_s=0.01,
        max_thrust_N=params.control.limits.max_thrust_N,
    )


def level_state(
    *, position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0)
) -> QuadState:
    return QuadState(
        position_world_m=np.array(position, dtype=float),
        velocity_world_mps=np.array(velocity, dtype=float),
        attitude_wb=np.array(quaternion, dtype=float),
        angular_velocity_body_radps=np.zeros(3, dtype=float),
    )


def rotation_of(quaternion: np.ndarray) -> np.ndarray:
    """``R_wb`` from a scalar-first quaternion (C-* convention)."""
    w, x, y, z = (float(v) for v in quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def thrust_direction(command: OuterLoopCommand) -> np.ndarray:
    return rotation_of(command.attitude_reference.q_ref_wb) @ np.array([0.0, 0.0, 1.0])


def tilt_rad(command: OuterLoopCommand) -> float:
    return float(np.arccos(np.clip(thrust_direction(command)[2], -1.0, 1.0)))


# ===========================================================================
# 1. Single-axis altitude recovery
# ===========================================================================
def test_altitude__below_reference__commands_upward_thrust(
    params, composition, vertical_config
) -> None:
    """One cycle of a pure altitude error: thrust above hover, level attitude."""
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0)

    command = controller.update(state=state, reference=reference)

    # a_des = kp * e_z = 1.0 * 1.0 = 1.0 m/s^2, so T = m*(a + g) = 1.0 + 9.80665
    expected = params.body.mass_kg * (1.0 + params.environment.gravity_mps2)
    assert command.total_thrust_N == pytest.approx(expected, rel=1e-12)
    assert command.total_thrust_N > params.body.mass_kg * params.environment.gravity_mps2
    # No horizontal demand, so the thrust is vertical and the attitude is identity.
    assert thrust_direction(command) == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)
    assert command.attitude_reference.q_ref_wb == pytest.approx(
        np.array([1.0, 0.0, 0.0, 0.0]), abs=1e-12
    )


def test_altitude__above_reference__commands_less_thrust_than_hover(
    params, composition, vertical_config
) -> None:
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 3.0))
    reference = AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0)

    command = controller.update(state=state, reference=reference)

    hover = params.body.mass_kg * params.environment.gravity_mps2
    assert command.total_thrust_N < hover
    assert thrust_direction(command) == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)


def test_altitude__hover_reference_at_hover_state__gives_exactly_mg(
    params, composition, vertical_config
) -> None:
    """The equilibrium check: zero error, zero rate, zero feedforward -> T = mg."""
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 5.0))
    reference = AltitudeReference(altitude_ref_m=5.0, yaw_ref_rad=0.0)

    command = controller.update(state=state, reference=reference)

    assert command.total_thrust_N == pytest.approx(
        params.body.mass_kg * params.environment.gravity_mps2, rel=1e-12
    )


def test_altitude__vertical_acceleration_command__matches_the_pd_terms(
    params, composition, vertical_config
) -> None:
    """a_des = a_ref + kp*e_z + kd*e_vz + ki*xi, checked against the injected gains."""
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0), velocity=(0.0, 0.0, 0.5))
    reference = AltitudeReference(
        altitude_ref_m=2.0, yaw_ref_rad=0.0, climb_rate_ref_mps=0.2, acceleration_ref_mps2=0.3
    )

    controller.update(state=state, reference=reference)
    status = controller.status()

    # e_z = 1.0, e_vz = 0.2 - 0.5 = -0.3, xi = 0 on the first cycle
    expected = 0.3 + vertical_config.kp * 1.0 + vertical_config.kd * (-0.3)
    assert status.acceleration_cmd_world_mps2[2] == pytest.approx(expected, rel=1e-12)
    # ... and the force is m*(a + g)
    expected_force_z = params.body.mass_kg * (expected + params.environment.gravity_mps2)
    assert status.required_force_world_N[2] == pytest.approx(expected_force_z, rel=1e-12)


# ===========================================================================
# 2. Horizontal direction preservation
# ===========================================================================
def test_horizontal__saturated_command__preserves_direction(
    params, composition, vertical_config, horizontal_config
) -> None:
    """A tilt-limited horizontal command is scaled in magnitude, never per component.

    Clipping ``x`` and ``y`` independently would rotate the resultant and accelerate the
    vehicle somewhere nobody asked for. The direction of the commanded horizontal
    acceleration must survive saturation exactly.
    """
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    # A demand far outside the tilt cone, deliberately NOT axis-aligned.
    reference = PositionReference(
        position_ref_world_m=np.array([100.0, 100.0, 0.0]), yaw_ref_rad=0.0
    )

    controller.update(state=state, reference=reference)
    status = controller.status()

    assert ControlSaturationFlag.HORIZONTAL_ACCEL_LIMIT in status.saturated
    commanded_xy = status.acceleration_cmd_world_mps2[:2]
    assert np.linalg.norm(commanded_xy) > 0.0
    # The raw demand was along [1, 1]; the limited command must be too.
    expected_direction = np.array([1.0, 1.0]) / math.sqrt(2.0)
    actual_direction = commanded_xy / np.linalg.norm(commanded_xy)
    assert actual_direction == pytest.approx(expected_direction, abs=1e-12)


def test_horizontal__unsaturated_command__is_passed_through(
    params, composition, vertical_config, horizontal_config
) -> None:
    """Below the tilt cone the command is untouched: a_des = kp * e_p (+ kd * e_v)."""
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    reference = PositionReference(position_ref_world_m=np.array([1.0, 0.0, 0.0]), yaw_ref_rad=0.0)

    controller.update(state=state, reference=reference)
    status = controller.status()

    assert ControlSaturationFlag.HORIZONTAL_ACCEL_LIMIT not in status.saturated
    assert status.acceleration_cmd_world_mps2[0] == pytest.approx(horizontal_config.kp, rel=1e-12)
    assert status.acceleration_cmd_world_mps2[1] == pytest.approx(0.0, abs=1e-15)


# ===========================================================================
# 3. Tilt constraint
# ===========================================================================
@pytest.mark.parametrize(
    "reference_position",
    [(1000.0, 0.0, 0.0), (0.0, 1000.0, 0.0), (700.0, -700.0, 0.0), (-1000.0, -1000.0, 0.0)],
)
def test_tilt__never_exceeded_for_any_large_demand(
    params, composition, vertical_config, horizontal_config, reference_position
) -> None:
    """Whatever the demand, the thrust direction stays inside the tilt cone."""
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    reference = PositionReference(
        position_ref_world_m=np.array(reference_position), yaw_ref_rad=0.0
    )

    command = controller.update(state=state, reference=reference)

    assert tilt_rad(command) <= params.control.attitude.max_tilt_rad + 1e-12


def test_tilt__at_the_bound__thrust_equals_vertical_force_over_cos(
    params, composition, vertical_config, horizontal_config
) -> None:
    """Tilt coupling: holding F_z at maximum tilt needs F_z / cos(theta_max).

    This is the `1/cos` factor that falls out of taking the magnitude of the force
    vector. It is asserted numerically because it is the single easiest place to
    double-compensate.
    """
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    reference = PositionReference(position_ref_world_m=np.array([100.0, 0.0, 0.0]), yaw_ref_rad=0.0)

    command = controller.update(state=state, reference=reference)
    status = controller.status()

    theta_max = params.control.attitude.max_tilt_rad
    # Hovering force at the boundary, since e_z = 0 and the vertical loop held hover.
    vertical_force = status.required_force_world_N[2]
    assert command.total_thrust_N == pytest.approx(vertical_force / math.cos(theta_max), rel=1e-12)
    assert tilt_rad(command) == pytest.approx(theta_max, rel=1e-12)
    assert command.total_thrust_N == pytest.approx(11.323744034696885, rel=1e-12)


def test_tilt__reference_rotation__third_column_is_the_thrust_direction() -> None:
    """`R @ z_b = b` by construction, and the frame is orthonormal with det = +1.

    These four properties are necessary but **not sufficient**: an earlier version of the
    builder satisfied every one of them while producing a 180 degree yaw (its `x_b` was
    `-h`, not `h`). The heading assertion below is what actually pins the convention, and
    it is deliberately part of this test so the two can never drift apart again.
    """
    direction = np.array([0.3, -0.4, 0.8660254037844386])
    direction = direction / np.linalg.norm(direction)
    yaw = 0.7

    rotation = build_reference_rotation(direction, yaw)

    assert rotation[:, 2] == pytest.approx(direction, abs=1e-12)
    assert rotation.T @ rotation == pytest.approx(np.eye(3), abs=1e-12)
    assert float(np.linalg.det(rotation)) == pytest.approx(1.0, rel=1e-12)
    # Tilt must not leak into heading: x_b is orthogonal to the thrust direction.
    assert float(rotation[:, 0] @ direction) == pytest.approx(0.0, abs=1e-12)
    # ... and the heading must point the SAME WAY as the heading vector, not opposite.
    heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    assert float(rotation[:, 0] @ heading) > 0.0


@pytest.mark.parametrize("yaw", [0.0, 0.35, -0.8, 1.9, -2.9])
def test_tilt__reference_rotation__pure_x_tilt_does_not_flip_the_heading(yaw: float) -> None:
    """The regression guard for the 180 degree yaw defect.

    A tilt purely in ``+x_w`` (the horizontal recovery direction) with a heading that is
    NOT aligned with it is exactly the case the original construction got wrong: it
    produced ``x_b = -h``, forcing the attitude loop into a half turn. Orthonormality,
    ``det = +1`` and ``R @ z_b = b`` all held, so nothing else in this file noticed.

    The assertion is the *defining* property rather than a closed-form value: ``x_b`` is
    the heading projected into the plane perpendicular to the thrust and renormalised.
    A sign flip fails it immediately; the projection's own cosine loss does not have to be
    re-derived in the test.
    """
    tilt = 0.25
    direction = np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])

    rotation = build_reference_rotation(direction, yaw)

    projected = heading - float(heading @ direction) * direction
    expected_x_b = projected / np.linalg.norm(projected)
    assert rotation[:, 0] == pytest.approx(expected_x_b, abs=1e-12)
    assert rotation[:, 2] == pytest.approx(direction, abs=1e-12)
    # The heading must point forward along x_b, never backwards.
    assert float(rotation[:, 0] @ heading) > 0.0


@pytest.mark.parametrize("tilt", [0.0, 0.05, 0.2, 0.5])
def test_tilt__reference_rotation__heading_is_never_flipped_at_zero_yaw(tilt: float) -> None:
    """At a commanded heading of zero the body `x` axis is exactly ``+x_w``-ward.

    With the heading in the tilt plane the projection is exact, so ``x_b`` aligns with
    ``h`` up to the ``cos(tilt)`` that the orthogonalisation must remove. A 180 degree
    error would make this negative.
    """
    direction = np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    rotation = build_reference_rotation(direction, 0.0)

    assert float(rotation[0, 0]) > 0.0
    assert float(rotation[:, 0] @ np.array([1.0, 0.0, 0.0])) == pytest.approx(
        math.cos(tilt), abs=1e-12
    )


def test_tilt__reference_rotation__unreachable_horizontal_thrust_is_refused() -> None:
    """A thrust parallel to the heading leaves no unique frame; refuse rather than guess."""
    with pytest.raises(ValueError, match="parallel to the heading"):
        # Thrust along +x_w with the heading also +x_w.
        build_reference_rotation(np.array([1.0, 0.0, 0.0]), 0.0)


def test_tilt__quaternion_conversion__is_unit_and_scalar_non_negative() -> None:
    rotation = build_reference_rotation(np.array([0.2, 0.1, 0.97]), 0.3)
    quaternion = quaternion_from_matrix(rotation)
    assert float(np.linalg.norm(quaternion)) == pytest.approx(1.0, rel=1e-12)
    assert quaternion[0] >= 0.0
    # Round trip: the quaternion must reproduce the same rotation matrix.
    assert rotation_of(quaternion) == pytest.approx(rotation, abs=1e-12)


# ===========================================================================
# 4. Zero-thrust degeneracy
# ===========================================================================
def test_degeneracy__descent_bound_keeps_the_force_positive(
    params, composition, vertical_config
) -> None:
    """At the descent bound F_z is still positive: 0.5 g leaves room above free fall.

    This pins the interaction rather than claiming a degeneracy that the bound prevents:
    ``a_des,z`` clamps at ``ratio_max_down * g = 0.5 g``, so ``F_z = m * 0.5 g > 0``. The
    degenerate case therefore needs ``a_des,z = -g`` exactly, which the bound makes
    unreachable through the loop - it can only arise from the composition layer being
    handed such a command (covered below).
    """
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = AltitudeReference(
        altitude_ref_m=1.0, yaw_ref_rad=0.0, acceleration_ref_mps2=-composition.gravity_mps2
    )

    command = controller.update(state=state, reference=reference)
    status = controller.status()

    assert status.acceleration_cmd_world_mps2[2] == pytest.approx(
        -vertical_config.ratio_max_down * composition.gravity_mps2, rel=1e-12
    )
    assert ControlSaturationFlag.VERTICAL_ACCEL_LIMIT in status.saturated
    assert status.required_force_world_N[2] > 0.0
    assert ControlSaturationFlag.THRUST_DIRECTION_DEGENERATE not in status.saturated
    assert command.total_thrust_N > 0.0


def test_degeneracy__degenerate_flag_and_vertical_flag_are_distinct(
    params, composition, vertical_config
) -> None:
    """'Vertical' and 'degenerate' are different things (P4-ZT-5).

    Hover has a vertical thrust direction but must NOT be reported as degenerate; the
    degenerate case must NOT be reported merely because the loop is at its descent bound.
    """
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 5.0))
    reference = AltitudeReference(altitude_ref_m=5.0, yaw_ref_rad=0.0)

    controller.update(state=state, reference=reference)
    status = controller.status()

    assert status.thrust_direction_world == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)
    assert ControlSaturationFlag.THRUST_DIRECTION_DEGENERATE not in status.saturated


def test_degeneracy__force_composition__zero_vertical_at_exactly_minus_g(
    params, composition
) -> None:
    """`compose_force_vector` yields F_z = 0 and the degenerate flag at a_z = -g.

    Driven directly so the exact boundary is exercised without having to defeat the
    descent bound in the loop.
    """

    result = compose_force_vector(
        acceleration_cmd_world_mps2=np.array([0.0, 0.0, -composition.gravity_mps2]),
        config=composition,
        horizontal_limit_N=None,
        max_thrust_N=None,
    )
    assert result.force_world_N[2] == pytest.approx(0.0, abs=1e-12)
    assert result.total_thrust_N == pytest.approx(0.0, abs=1e-12)
    assert result.degenerate is True


def test_degeneracy__degenerate_force__still_yields_level_attitude_with_yaw(
    params, composition
) -> None:
    """At zero force the attitude reference stays a valid unit quaternion, level and yawed."""
    quaternion = reference_attitude_quaternion(
        np.array([0.0, 0.0, 0.0]), math.pi / 3.0, epsilon_N=1e-9
    )
    assert float(np.linalg.norm(quaternion)) == pytest.approx(1.0, rel=1e-12)
    command = OuterLoopCommand(
        attitude_reference=AttitudeReference(q_ref_wb=quaternion), total_thrust_N=0.0
    )
    # Level attitude: the thrust direction is +z_w even though the input vector was zero.
    assert thrust_direction(command) == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)
    # And the heading is still the one asked for.
    rotation = rotation_of(command.attitude_reference.q_ref_wb)
    assert rotation[:, 0][:2] == pytest.approx(
        [math.cos(math.pi / 3.0), math.sin(math.pi / 3.0)], abs=1e-12
    )


# ===========================================================================
# 5. yaw_ref propagation
# ===========================================================================
@pytest.mark.parametrize("yaw", [0.0, 0.4, -0.9, math.pi / 2, math.pi, -2.8])
def test_yaw__is_reproduced_exactly_when_thrust_is_vertical(
    params, composition, vertical_config, yaw
) -> None:
    """Level flight: the heading equals yaw_ref exactly, not approximately.

    This is the common path (hover walks it every cycle), and it is exact because the
    vertical degeneracy falls back to the heading rather than to an arbitrary axis.
    """
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = AltitudeReference(altitude_ref_m=1.0, yaw_ref_rad=yaw)

    command = controller.update(state=state, reference=reference)
    rotation = rotation_of(command.attitude_reference.q_ref_wb)

    assert rotation[:, 2] == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)
    assert rotation[:, 0][:2] == pytest.approx([math.cos(yaw), math.sin(yaw)], abs=1e-12)


def test_yaw__altitude_reference_requires_it() -> None:
    """The Phase 4-3 ruling made `yaw_ref_rad` required, not optional."""
    with pytest.raises(TypeError):
        AltitudeReference(altitude_ref_m=1.0)  # type: ignore[call-arg]


@pytest.mark.parametrize("yaw", [0.0, 0.6, -1.2])
def test_yaw__is_preserved_in_the_horizontal_case_too(
    params, composition, vertical_config, horizontal_config, yaw
) -> None:
    """With tilt, the heading is the closest achievable one - and it is still yaw-driven.

    The demanded heading lies in the plane perpendicular to the thrust direction, so the
    exact ``yaw_ref`` is not reachable; what must hold is that ``x_b`` is orthogonal to the
    thrust axis and rotates with ``yaw_ref``.
    """
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    reference = PositionReference(position_ref_world_m=np.array([2.0, 0.0, 0.0]), yaw_ref_rad=yaw)

    command = controller.update(state=state, reference=reference)
    rotation = rotation_of(command.attitude_reference.q_ref_wb)
    direction = rotation[:, 2]

    assert float(rotation[:, 0] @ direction) == pytest.approx(0.0, abs=1e-12)
    # The horizontal component of x_b follows the commanded heading.
    heading_angle = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    assert math.cos(heading_angle - yaw) > 0.0


# ===========================================================================
# 6. The two controllers' restriction relation
# ===========================================================================
def test_restriction__position_loop_with_zero_horizontal_error_equals_altitude_loop(
    params, composition, vertical_config, horizontal_config
) -> None:
    """`P4-CP-2`: the altitude loop is the position loop restricted to zero horizontal error.

    Same state, same vertical reference, and a horizontal reference equal to the current
    horizontal state. The two commands must agree exactly - this is what the shared
    implementation buys, and it would fail if the vertical channel were duplicated.
    """
    altitude = make_altitude(params, composition, vertical_config)
    position = make_position(params, composition, vertical_config, horizontal_config)

    state = level_state(position=(0.0, 0.0, 1.5), velocity=(0.0, 0.0, -0.2))
    altitude_reference = AltitudeReference(altitude_ref_m=2.5, yaw_ref_rad=0.35)
    position_reference = PositionReference(
        position_ref_world_m=np.array([state.position_world_m[0], state.position_world_m[1], 2.5]),
        yaw_ref_rad=0.35,
    )

    altitude_command = altitude.update(state=state, reference=altitude_reference)
    position_command = position.update(state=state, reference=position_reference)

    assert position_command.total_thrust_N == pytest.approx(
        altitude_command.total_thrust_N, rel=1e-12
    )
    assert position_command.attitude_reference.q_ref_wb == pytest.approx(
        altitude_command.attitude_reference.q_ref_wb, abs=1e-12
    )


def test_restriction__holds_over_many_cycles_with_growing_integrals(
    params, composition, vertical_config, horizontal_config
) -> None:
    """The equivalence must survive the integrals, not just the first cycle."""
    altitude = make_altitude(params, composition, vertical_config)
    position = make_position(params, composition, vertical_config, horizontal_config)

    state = level_state(position=(0.0, 0.0, 1.0))
    for _ in range(25):
        altitude_command = altitude.update(
            state=state, reference=AltitudeReference(altitude_ref_m=3.0, yaw_ref_rad=0.1)
        )
        position_command = position.update(
            state=state,
            reference=PositionReference(
                position_ref_world_m=np.array([0.0, 0.0, 3.0]), yaw_ref_rad=0.1
            ),
        )
        assert position_command.total_thrust_N == pytest.approx(
            altitude_command.total_thrust_N, rel=1e-12
        )
    # The integral really did accumulate (otherwise the test would be vacuous).
    assert altitude.status().integral_vertical > 0.0
    assert position.status().integral_vertical == pytest.approx(
        altitude.status().integral_vertical, rel=1e-12
    )
    # ... and the horizontal integral stayed exactly zero.
    assert position.status().integral_horizontal == pytest.approx(np.zeros(3), abs=0.0)


def test_restriction__altitude_loop_is_purely_vertical(
    params, composition, vertical_config
) -> None:
    """`P4-AC-9..11`: horizontal state must not influence the altitude loop at all."""
    controller = make_altitude(params, composition, vertical_config)
    reference = AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0)

    baseline = controller.update(state=level_state(position=(0.0, 0.0, 1.0)), reference=reference)
    controller.reset()
    disturbed = controller.update(
        state=level_state(position=(50.0, -30.0, 1.0), velocity=(5.0, -3.0, 0.0)),
        reference=reference,
    )

    assert disturbed.total_thrust_N == pytest.approx(baseline.total_thrust_N, rel=1e-12)
    assert disturbed.attitude_reference.q_ref_wb == pytest.approx(
        baseline.attitude_reference.q_ref_wb, abs=1e-12
    )


# ===========================================================================
# 7. Integral timing
# ===========================================================================
def test_integral__increment_identity_over_one_cycle() -> None:
    """Un-saturated: xi(k+1) - xi(k) == dt * e_z, per the frozen recurrence."""
    config = VerticalChannelConfig(
        kp=1.0, kd=1.8, ratio_ki=0.5, a_max_up_mps2=4.9, ratio_max_down=0.5, integral_limit_m_s=2.0
    )

    channel = VerticalChannel(config, gravity_mps2=9.80665)
    error = 0.25
    channel.update(
        position_error_m=error,
        velocity_error_mps=0.0,
        acceleration_ref_mps2=0.0,
        dt_s=0.01,
    )
    assert channel.integral == pytest.approx(0.01 * error, rel=1e-15)

    before = channel.integral
    channel.update(
        position_error_m=error,
        velocity_error_mps=0.0,
        acceleration_ref_mps2=0.0,
        dt_s=0.01,
    )
    assert channel.integral - before == pytest.approx(0.01 * error, rel=1e-15)


def test_integral__output_uses_xi_k_not_xi_k_plus_1() -> None:
    """The ordering discipline (`P4-C-6`): no one-step lead.

    Run one cycle with xi = 0. If the implementation used the freshly advanced xi for the
    output, the command would include ``ki * dt * e_z`` that the frozen recurrence does
    not allow. The first cycle's command must equal the pure PD value exactly.
    """
    config = VerticalChannelConfig(
        kp=1.0,
        kd=1.8,
        ratio_ki=0.5,
        a_max_up_mps2=100.0,
        ratio_max_down=1.0,
        integral_limit_m_s=2.0,
    )

    channel = VerticalChannel(config, gravity_mps2=9.80665)
    error = 1.0
    step = channel.update(
        position_error_m=error,
        velocity_error_mps=0.0,
        acceleration_ref_mps2=0.0,
        dt_s=0.01,
    )
    # Pure PD: a = kp * e = 1.0. A one-step lead would add ki*dt*e = 0.5*0.01 = 0.005.
    assert step.acceleration_cmd_mps2 == pytest.approx(1.0, rel=1e-15)
    assert channel.integral == pytest.approx(0.01, rel=1e-15)


def test_integral__frozen_when_saturated_and_advanced_again_when_released() -> None:
    """Conditional integration: freeze, never zero, and resume (RC-AW4 semantics)."""
    config = VerticalChannelConfig(
        kp=1.0,
        kd=1.8,
        ratio_ki=0.5,
        a_max_up_mps2=1.0,
        ratio_max_down=0.5,
        integral_limit_m_s=100.0,
    )

    channel = VerticalChannel(config, gravity_mps2=9.80665)

    # Saturated cycle: e_z = 5 -> raw = 5 > a_max_up = 1, so the integral must not move.
    step = channel.update(
        position_error_m=5.0, velocity_error_mps=0.0, acceleration_ref_mps2=0.0, dt_s=0.01
    )
    assert step.saturated is True
    assert channel.gate == 0.0
    assert channel.integral == 0.0  # frozen at its previous value (zero)

    # Releasing the error lets it advance again - the frozen value was not discarded.
    step = channel.update(
        position_error_m=0.1, velocity_error_mps=0.0, acceleration_ref_mps2=0.0, dt_s=0.01
    )
    assert step.saturated is False
    assert channel.gate == 1.0
    assert channel.integral == pytest.approx(0.001, rel=1e-15)


def test_integral__seed_then_freeze_keeps_the_seed() -> None:
    """The frozen value is preserved bit-for-bit, not decayed or zeroed."""
    config = VerticalChannelConfig(
        kp=1.0,
        kd=0.0,
        ratio_ki=1.0,
        a_max_up_mps2=100.0,
        ratio_max_down=1.0,
        integral_limit_m_s=100.0,
    )

    channel = VerticalChannel(config, gravity_mps2=9.80665)
    channel.update(
        position_error_m=1.0, velocity_error_mps=0.0, acceleration_ref_mps2=0.0, dt_s=0.1
    )
    seeded = channel.integral
    assert seeded == pytest.approx(0.1, rel=1e-15)

    # Now saturate hard with the opposite sign.
    channel.update(
        position_error_m=-1000.0, velocity_error_mps=0.0, acceleration_ref_mps2=0.0, dt_s=0.1
    )
    assert channel.integral == seeded  # unchanged, exactly


def test_integral__horizontal_and_vertical_freeze_independently(
    params, composition, vertical_config, horizontal_config
) -> None:
    """A tilt-limited horizontal command must not freeze the vertical integral.

    The two saturate for different physical reasons (thrust capability vs tilt
    capability), so a single global gate would misread a turn as a thrust shortfall.
    """
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    # Horizontal error large enough to saturate the tilt bound, vertical error present too.
    reference = PositionReference(position_ref_world_m=np.array([50.0, 0.0, 2.0]), yaw_ref_rad=0.0)

    controller.update(state=state, reference=reference)
    status = controller.status()

    assert ControlSaturationFlag.HORIZONTAL_ACCEL_LIMIT in status.saturated
    assert ControlSaturationFlag.INTEGRAL_FROZEN_HORIZONTAL in status.saturated
    assert ControlSaturationFlag.INTEGRAL_FROZEN_VERTICAL not in status.saturated
    assert status.integral_vertical > 0.0
    assert status.integral_horizontal == pytest.approx(np.zeros(3), abs=0.0)


def test_integral__thrust_limit_does_not_freeze_the_vertical_integral(
    params, composition, vertical_config
) -> None:
    """`P4-IW-7`: the amplitude bound acts on T, not on the vertical demand.

    ``F_z`` is fixed before ``max_thrust_N`` is applied, so a thrust-limited cycle must
    still let the vertical integral advance - otherwise "not enough thrust" would wrongly
    suppress "altitude correction".
    """
    tiny = VerticalChannelConfig(
        kp=1.0,
        kd=1.8,
        ratio_ki=0.5,
        a_max_up_mps2=4.9,
        ratio_max_down=0.5,
        integral_limit_m_s=2.0,
    )
    controller = AltitudeController(
        config=tiny, composition=composition, dt_s=0.01, max_thrust_N=1.0
    )
    state = level_state(position=(0.0, 0.0, 1.0))

    controller.update(state=state, reference=AltitudeReference(altitude_ref_m=1.0, yaw_ref_rad=0.0))
    status = controller.status()

    assert ControlSaturationFlag.THRUST_LIMIT in status.saturated
    assert ControlSaturationFlag.INTEGRAL_FROZEN_VERTICAL not in status.saturated
    assert status.integral_vertical == pytest.approx(0.0, abs=0.0)  # e_z = 0, so no growth
    # With an error, the integral advances even though thrust is clipped.
    controller.update(state=state, reference=AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0))
    assert controller.status().integral_vertical > 0.0
    assert ControlSaturationFlag.THRUST_LIMIT in controller.status().saturated


# ===========================================================================
# 8. reset behaviour
# ===========================================================================
def test_reset__clears_the_integral_and_is_never_implicit(
    params, composition, vertical_config
) -> None:
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0)

    for _ in range(5):
        controller.update(state=state, reference=reference)
    assert controller.status().integral_vertical > 0.0

    controller.reset()
    controller.update(state=state, reference=reference)

    # After reset the integral restarts from zero, so the first cycle is pure PD again.
    expected = vertical_config.kp * 1.0
    assert controller.status().integral_vertical == pytest.approx(0.01 * 1.0, rel=1e-15)
    assert controller.status().acceleration_cmd_world_mps2[2] == pytest.approx(expected, rel=1e-15)


def test_reset__does_not_rewind_the_step_counter(params, composition, vertical_config) -> None:
    """The counter indexes the log; rewinding it would alias two different cycles."""
    controller = make_altitude(params, composition, vertical_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = AltitudeReference(altitude_ref_m=1.0, yaw_ref_rad=0.0)

    for _ in range(3):
        controller.update(state=state, reference=reference)
    assert controller.step_count == 3

    controller.reset()
    assert controller.step_count == 3


def test_reset__is_not_called_by_saturation(params, composition) -> None:
    """A saturated loop must NOT silently clear its own integral (RC-I5 discipline)."""
    config = VerticalChannelConfig(
        kp=1.0,
        kd=0.0,
        ratio_ki=1.0,
        a_max_up_mps2=0.5,
        ratio_max_down=0.5,
        integral_limit_m_s=100.0,
    )
    controller = AltitudeController(
        config=config, composition=composition, dt_s=0.1, max_thrust_N=None
    )
    state = level_state(position=(0.0, 0.0, 1.0))

    # Seed the integral while un-saturated.
    controller.update(state=state, reference=AltitudeReference(altitude_ref_m=1.1, yaw_ref_rad=0.0))
    seeded = controller.status().integral_vertical
    assert seeded > 0.0

    # Now saturate; the integral must be preserved, not cleared.
    controller.update(
        state=state, reference=AltitudeReference(altitude_ref_m=10.0, yaw_ref_rad=0.0)
    )
    status = controller.status()
    assert ControlSaturationFlag.VERTICAL_ACCEL_LIMIT in status.saturated
    assert status.integral_vertical == seeded


def test_reset__position_clears_both_integrals(
    params, composition, vertical_config, horizontal_config
) -> None:
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state(position=(0.0, 0.0, 1.0))
    reference = PositionReference(position_ref_world_m=np.array([1.0, 1.0, 2.0]), yaw_ref_rad=0.0)

    for _ in range(5):
        controller.update(state=state, reference=reference)
    status = controller.status()
    assert status.integral_vertical != 0.0
    assert np.linalg.norm(status.integral_horizontal) > 0.0

    controller.reset()
    controller.update(state=state, reference=reference)
    status = controller.status()
    assert status.integral_vertical == pytest.approx(0.01 * 1.0, rel=1e-15)
    assert status.integral_horizontal == pytest.approx(0.01 * np.array([1.0, 1.0, 0.0]), rel=1e-15)


# ===========================================================================
# 9. Output contract and the Prohibitions
# ===========================================================================
def test_contract__output_is_an_outer_loop_command(
    params, composition, vertical_config, horizontal_config
) -> None:
    altitude_command = make_altitude(params, composition, vertical_config).update(
        state=level_state(position=(0.0, 0.0, 1.0)),
        reference=AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0),
    )
    position_command = make_position(
        params, composition, vertical_config, horizontal_config
    ).update(
        state=level_state(),
        reference=PositionReference(
            position_ref_world_m=np.array([1.0, 0.0, 1.0]), yaw_ref_rad=0.0
        ),
    )
    for command in (altitude_command, position_command):
        assert type(command) is OuterLoopCommand
        assert command.total_thrust_N >= 0.0
        assert command.attitude_reference.q_ref_wb.shape == (4,)
        # No torque anywhere in the outer loop: that belongs to the rate loop (D-041).
        assert not hasattr(command, "torque_body_Nm")


def test_contract__negative_thrust_is_refused() -> None:
    """A magnitude cannot be negative; silently clipping would hide a sign error."""
    from controllers.reference import AttitudeReference

    with pytest.raises(ValueError, match="must be >= 0"):
        OuterLoopCommand(
            attitude_reference=AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0])),
            total_thrust_N=-1.0,
        )


def test_contract__output_feeds_the_frozen_pipeline_unchanged(
    params, composition, vertical_config, horizontal_config
) -> None:
    """Integration: the outer loop's command drives ``ControllerPipeline`` as-is.

    No adapter object is needed - ``step`` already takes a reference and a thrust, which
    is exactly what ``OuterLoopCommand`` carries (D-052). The thrust must arrive at the
    ``Wrench`` byte-for-byte: rewriting it anywhere in between would be a silent
    modification of the control demand (RC-8 / FB-4).
    """
    from controllers import ControllerPipeline
    from controllers.attitude import AttitudeController
    from controllers.rate import RateController

    inertia = np.diag(
        [
            params.body.inertia_kgm2.Ixx,
            params.body.inertia_kgm2.Iyy,
            params.body.inertia_kgm2.Izz,
        ]
    )
    pipeline = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate, inertia_kgm2=inertia, dt_control_s=0.01
        ),
    )
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    command = controller.update(
        state=state,
        reference=PositionReference(
            position_ref_world_m=np.array([5.0, 3.0, 10.0]), yaw_ref_rad=0.4
        ),
    )

    step = pipeline.step(
        state=state,
        reference=command.attitude_reference,
        total_thrust_N=command.total_thrust_N,
        dt_control_s=0.01,
    )

    assert step.wrench.total_thrust_N == command.total_thrust_N
    assert step.wrench.total_thrust_N > 0.0
    # The attitude loop turned the reference into a rate command; the outer loop supplied
    # zero rate feedforward, so the command is purely proportional to the attitude error.
    assert step.command.omega_ref_body_radps.shape == (3,)


def test_contract__pipeline_rejects_the_outer_period_loudly(
    params, composition, vertical_config, horizontal_config
) -> None:
    """Passing the outer period instead of the inner one must fail, not silently rescale.

    The outer loop runs more slowly than the pipeline's control period; the pipeline
    checks the ``dt`` it is given against the period the rate loop was built with, so
    confusing the two is caught on the first step rather than mis-scaling the integral
    and derivative terms (D-035 / D-052).
    """
    from controllers import ControllerPipeline, PipelineStepError
    from controllers.attitude import AttitudeController
    from controllers.rate import RateController

    inertia = np.diag(
        [
            params.body.inertia_kgm2.Ixx,
            params.body.inertia_kgm2.Iyy,
            params.body.inertia_kgm2.Izz,
        ]
    )
    pipeline = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate, inertia_kgm2=inertia, dt_control_s=0.01
        ),
    )
    controller = make_position(params, composition, vertical_config, horizontal_config)
    state = level_state()
    command = controller.update(
        state=state,
        reference=PositionReference(
            position_ref_world_m=np.array([1.0, 0.0, 1.0]), yaw_ref_rad=0.0
        ),
    )

    with pytest.raises(PipelineStepError):
        pipeline.step(
            state=state,
            reference=command.attitude_reference,
            total_thrust_N=command.total_thrust_N,
            # The outer loop's own period, which is NOT the pipeline's.
            dt_control_s=controller.dt_s * 10.0,
        )


def test_contract__no_allocation_feedback_parameter(
    params, composition, vertical_config, horizontal_config
) -> None:
    """Constraint ⑥: AllocationFeedback must not enter the outer loop."""
    import inspect

    for method in (
        AltitudeController.update,
        PositionController.update,
        AltitudeController.__init__,
        PositionController.__init__,
    ):
        parameters = inspect.signature(method).parameters
        assert "feedback" not in parameters
        assert not any("AllocationFeedback" in str(p.annotation) for p in parameters.values())


def _executable_source(path) -> str:
    """Source with docstrings removed, so prose cannot trip a name-based scan.

    A plain text search would flag the module docstrings that *state* these prohibitions
    ("no ParamLoader", "no Euler angles"), which is the opposite of useful: the honest
    documentation of a rule would fail the rule's own check. Parsing and dropping
    docstrings leaves only what actually runs.
    """
    import ast

    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if (
                body
                and isinstance(body[0], ast.Expr)
                and isinstance(body[0].value, ast.Constant)
                and isinstance(body[0].value.value, str)
            ):
                node.body = body[1:]
    return ast.unparse(tree)


def test_contract__no_euler_angles_in_the_source() -> None:
    """The outer loop must not use Euler angles as an internal representation."""
    import pathlib

    directory = pathlib.Path(__file__).resolve().parents[2] / "controllers" / "position"
    for path in sorted(directory.glob("*.py")):
        source = _executable_source(path).lower()
        for banned in ("euler", "roll_pitch_yaw", "as_euler", "to_euler"):
            assert banned not in source, f"{banned!r} found in {path.name}"


def test_contract__controllers_do_not_read_files_or_import_downstream() -> None:
    """Rules A2/A4/A7: injection only, and never the layers below.

    Imports are checked as imports, not as text, so a docstring that names
    ``ParamLoader`` to explain why it is absent does not count as importing it.
    """
    import ast
    import pathlib

    directory = pathlib.Path(__file__).resolve().parents[2] / "controllers" / "position"
    for path in sorted(directory.glob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imported: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.update(alias.name for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module)
        for module in imported:
            assert not module.startswith("core.params"), f"{path.name} imports {module}"
            assert not module.startswith("core.dynamics"), f"{path.name} imports {module}"
            assert not module.startswith("core.motor"), f"{path.name} imports {module}"
            assert not module.startswith("core.mixer"), f"{path.name} imports {module}"

    # And no file access anywhere in the executed bodies.
    for path in sorted(directory.glob("*.py")):
        source = _executable_source(path)
        assert "ParamLoader" not in source, f"{path.name} references ParamLoader"
        assert "open(" not in source, f"{path.name} opens a file"


def _is_stub(node: ast.FunctionDef) -> bool:
    """True when the function body is a bare ``...`` placeholder."""
    if not node.body:
        return False
    first = node.body[0]
    if not (isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant)):
        return False
    return first.value.value is Ellipsis


def test_contract__no_ellipsis_or_placeholder_left_in_the_implementation() -> None:
    """No stubbed-out bodies: every public method must have a real implementation."""
    import ast
    import pathlib

    directory = pathlib.Path(__file__).resolve().parents[2] / "controllers" / "position"
    for path in sorted(directory.glob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef) and _is_stub(node):
                raise AssertionError(f"{path.name}:{node.name} is a stub")
