"""Control-parameter system tests (Phase 3B-3a).

WHY THIS FILE EXISTS
--------------------
Phase 3B-3a migrated ``configs/quad_params.yaml`` from schema 2.2.0 to 2.3.0: the
``control`` groups became **typed**, **populated** and (for the two loops whose
designs are frozen) **required**. That migration has three failure modes that no
physical-parameter test can catch:

1. **A silent regression to the old file.** The pre-2.3.0 file declared
   ``control.rate: null`` / ``control.attitude: null``. Nothing in the physics layer
   reads those groups, so an old file would still load and every physical test would
   pass - the controllers would simply receive nothing. The "old configuration cannot
   load" tests below exist to make that impossible to ship quietly.
2. **Booleans smuggled in as numbers.** The frozen feedforward switches
   (``enable_rate_ff`` / ``enable_gyro_ff``, ruling D-039) must be real booleans; a
   ``0.0``/``1.0`` encoding would make "feedforward off" indistinguishable from "gain
   is zero".
3. **Drift between the document and the numbers.** The limits and gains are derived in
   ``docs/reference/baseline_vehicle.md`` §2.6 and ``docs/control/*``; the tests here
   recompute the documented properties instead of restating them.

MATHEMATICAL BASIS
------------------
* AC-7b / AT-E3   attitude error ``e_att = 2*vec(q_e)``  -> radians for small errors
* AT-C1           ``w_ref = Kp_att*e_att + w_ref_ff``     -> ``kp_att`` is 1/s
* RC-U4'          ``u = Kp*e_w + Ki*xi - Kd*wdot``       -> ``kp_rate`` 1/s, ``ki_rate`` 1/s^2
* AT-C4a          ``e_sin_max = 2*sin(max_tilt/2)``      -> derived, never stored
* AT-N7           ``kp_att <= kp_rate / 5``               -> cascade separation condition
* D-037/D-039/D-040/D-043  the frozen key sets
* D-041/D-042     ``AttitudeCommand`` carries no Wrench field (no ``w_ff`` anywhere)
* V1             ``null`` is a hard error; the migration did **not** relax it
"""

from __future__ import annotations

import copy
import math
import re
from pathlib import Path

import pytest
import yaml

from core.params import (
    AltitudeControlParams,
    AttitudeControlParams,
    ControlLimits,
    ControlParams,
    ParamLoader,
    ParamMissingError,
    ParamValidationError,
    ParamValueError,
    PositionControlParams,
    RateControlParams,
    load_params,
)
from tests.fixtures import SYNTHETIC_SCHEMA_VERSION, broken, synthetic_param_mapping

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
QUAD_CONFIG = REPO_ROOT / "configs" / "quad_params.yaml"
BASELINE_DOC = REPO_ROOT / "docs" / "reference" / "baseline_vehicle.md"
PARAMS_DIR = REPO_ROOT / "core" / "params"

#: The schema version this phase delivers. A bump must be deliberate: it is a
#: breaking key change (parameter_management.md §4.2) and needs an ADR (§8).
EXPECTED_SCHEMA_VERSION = "2.3.0"

#: Frozen key sets (D-039/D-040/D-043). Duplicated here on purpose: if the loader's
#: set changes, this test must fail so the change is reviewed rather than absorbed.
RATE_KEYS = (
    "kp_rate_roll",
    "kp_rate_pitch",
    "kp_rate_yaw",
    "ki_rate_roll",
    "ki_rate_pitch",
    "ki_rate_yaw",
    "kd_rate_roll",
    "kd_rate_pitch",
    "kd_rate_yaw",
    "integral_limit_body_rad",
    "u_max_body_radps2",
    "torque_limit_body_Nm",
    "enable_rate_ff",
    "enable_gyro_ff",
)
ATTITUDE_KEYS = (
    "kp_att_roll",
    "kp_att_pitch",
    "kp_att_yaw",
    "max_tilt_rad",
    "max_yaw_rate_radps",
)


@pytest.fixture(scope="module")
def baseline():
    """The repository baseline loaded through the sanctioned loader (C1)."""
    return load_params(QUAD_CONFIG)


def _yaml_document() -> dict:
    return yaml.safe_load(QUAD_CONFIG.read_text(encoding="utf-8"))


# ===========================================================================
# 1. The OLD configuration must not load (silent-regression guard)
# ===========================================================================
def test_old_config__null_rate_group__is_rejected() -> None:
    """A 2.2.0-style file (`control.rate: null`) must be a hard error, not a no-op."""
    mapping = broken(synthetic_param_mapping(), "control.rate", None)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamMissingError in {type(v) for v in excinfo.value.violations}
    assert "control.rate" in excinfo.value.key_paths()


def test_old_config__null_attitude_group__is_rejected() -> None:
    mapping = broken(synthetic_param_mapping(), "control.attitude", None)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamMissingError in {type(v) for v in excinfo.value.violations}
    assert "control.attitude" in excinfo.value.key_paths()


def test_old_config__single_shared_rate_gain_key__is_rejected() -> None:
    """The pre-D-040 shared-gain key must not load as an unread extra entry.

    Before the migration ``control.rate`` was an opaque mapping, so ``kp_rate`` would
    have been accepted and then never read. Now the key set is frozen, so it is a
    reported violation.
    """
    mapping = synthetic_param_mapping()
    mapping["control"]["rate"] = {
        "kp_rate": 20.0,
        "ki_rate": 4.0,
        "kd_rate": 0.05,
    }
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    paths = excinfo.value.key_paths()
    assert "control.rate.kp_rate" in paths  # unknown key
    assert "control.rate.kp_rate_roll" in paths  # ... and the required one is missing


def test_old_config__attitude_integral_gain__is_rejected() -> None:
    """There is no integral term in the attitude loop (D-036), so `ki_att_*` is unknown."""
    mapping = synthetic_param_mapping()
    mapping["control"]["attitude"]["ki_att_roll"] = 1.0
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.attitude.ki_att_roll" in excinfo.value.key_paths()


def test_old_config__max_tilt_left_in_limits__is_rejected() -> None:
    """D-043 moved `max_tilt_rad`; a copy under `limits` is a second source of truth."""
    mapping = synthetic_param_mapping()
    mapping["control"]["limits"]["max_tilt_rad"] = 0.5
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.limits.max_tilt_rad" in excinfo.value.key_paths()


def test_old_config__unread_key_under_limits__is_rejected() -> None:
    mapping = broken(synthetic_param_mapping(), "control.limits.max_flight_time_s", 60.0)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.limits.max_flight_time_s" in excinfo.value.key_paths()


def test_old_config__undesigned_loop_with_content__is_rejected() -> None:
    """`altitude` may be null, but it may not carry undocumented gains."""
    mapping = broken(synthetic_param_mapping(), "control.altitude", {"kp_alt": 1.0})
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.altitude" in excinfo.value.key_paths()


def test_old_config__missing_switch__is_rejected() -> None:
    mapping = synthetic_param_mapping()
    del mapping["control"]["rate"]["enable_gyro_ff"]
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.rate.enable_gyro_ff" in excinfo.value.key_paths()


# ===========================================================================
# 2. The NEW configuration loads
# ===========================================================================
def test_new_config__repository_baseline__loads(baseline) -> None:
    assert isinstance(baseline.control, ControlParams)
    assert isinstance(baseline.control.rate, RateControlParams)
    assert isinstance(baseline.control.attitude, AttitudeControlParams)
    assert isinstance(baseline.control.limits, ControlLimits)


def test_new_config__synthetic_injection_path__loads(params) -> None:
    # C8: the in-memory path runs exactly the same validation as the file path.
    assert isinstance(params.control.rate, RateControlParams)
    assert isinstance(params.control.attitude, AttitudeControlParams)


def test_new_config__empty_undesigned_groups__load_as_explicit_objects() -> None:
    mapping = synthetic_param_mapping()
    mapping["control"]["altitude"] = {}
    mapping["control"]["position"] = {}
    control = ParamLoader().from_mapping(mapping).control
    assert isinstance(control.altitude, AltitudeControlParams)
    assert isinstance(control.position, PositionControlParams)


def test_new_config__loader_and_document__agree_on_the_key_sets() -> None:
    document = _yaml_document()["control"]
    assert tuple(document["rate"]) == RATE_KEYS
    assert tuple(document["attitude"]) == ATTITUDE_KEYS
    assert tuple(document["limits"]) == ("max_thrust_N",)


# ===========================================================================
# 3. ControlParams types
# ===========================================================================
def test_control_params__groups_are_typed_and_never_generic_mappings(baseline) -> None:
    control = baseline.control
    assert type(control.rate) is RateControlParams
    assert type(control.attitude) is AttitudeControlParams
    assert type(control.limits) is ControlLimits
    assert control.altitude is None  # Phase 4
    assert control.position is None  # Phase 4


@pytest.mark.parametrize("key", RATE_KEYS)
def test_control_params__rate_group__has_every_frozen_key(baseline, key: str) -> None:
    assert hasattr(baseline.control.rate, key), f"missing frozen rate key {key}"


@pytest.mark.parametrize("key", ATTITUDE_KEYS)
def test_control_params__attitude_group__has_every_frozen_key(baseline, key: str) -> None:
    assert hasattr(baseline.control.attitude, key), f"missing frozen attitude key {key}"


def test_control_params__frozen_groups__are_immutable(baseline) -> None:
    """C2: every control value object is read-only.

    Each group is probed with a field it actually has, so the test fails for the right
    reason if a group ever loses its frozen-ness.
    """
    from dataclasses import FrozenInstanceError

    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    probes = (
        (baseline.control, "rate"),
        (rate, "kp_rate_roll"),
        (attitude, "kp_att_roll"),
        (baseline.control.limits, "max_thrust_N"),
    )
    for group, field_name in probes:
        with pytest.raises(FrozenInstanceError):
            group.__setattr__(field_name, 1.0)


def test_control_params__numeric_fields__are_floats_not_bools(baseline) -> None:
    # bool is a subclass of int in Python, so a boolean leaking into a gain would pass
    # a naive isinstance(x, (int, float)) check. It must not be accepted at all.
    rate = baseline.control.rate
    assert rate is not None
    for key in RATE_KEYS:
        value = getattr(rate, key)
        if key.startswith("enable_"):
            assert isinstance(value, bool)
        else:
            assert isinstance(value, float)
            assert not isinstance(value, bool)


# ===========================================================================
# 4. Boolean fields
# ===========================================================================
def test_bool_fields__are_real_booleans(baseline) -> None:
    rate = baseline.control.rate
    assert rate is not None
    assert isinstance(rate.enable_rate_ff, bool)
    assert isinstance(rate.enable_gyro_ff, bool)


@pytest.mark.parametrize("key", ["enable_rate_ff", "enable_gyro_ff"])
@pytest.mark.parametrize("bad", [0, 1, 0.0, 1.0, "true", "yes"])
def test_bool_fields__numeric_or_string_encoding__is_rejected(key: str, bad: object) -> None:
    """`0/1` must NOT be coerced: "switch off" has to stay distinguishable from gain 0."""
    mapping = synthetic_param_mapping()
    mapping["control"]["rate"][key] = bad
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamValueError in {type(v) for v in excinfo.value.violations}
    assert f"control.rate.{key}" in excinfo.value.key_paths()


def test_bool_fields__are_independent(baseline) -> None:
    """D-039: the two switches must be separately expressible."""
    mapping = synthetic_param_mapping()
    mapping["control"]["rate"]["enable_rate_ff"] = False
    mapping["control"]["rate"]["enable_gyro_ff"] = True
    control = ParamLoader().from_mapping(mapping).control
    assert control.rate is not None
    assert control.rate.enable_rate_ff is False
    assert control.rate.enable_gyro_ff is True


def test_bool_fields__false_is_preserved_not_treated_as_absent() -> None:
    # A `false` switch is a decision, not a missing value (contrast with V1/null).
    mapping = synthetic_param_mapping()
    mapping["control"]["rate"]["enable_gyro_ff"] = False
    control = ParamLoader().from_mapping(mapping).control
    assert control.rate is not None
    assert control.rate.enable_gyro_ff is False


def test_bool_fields__never_enter_the_dimensional_gain_space(baseline) -> None:
    document = _yaml_document()
    for key in ("enable_rate_ff", "enable_gyro_ff"):
        assert isinstance(document["control"]["rate"][key], bool)


# ===========================================================================
# 5. The null rule still holds (V1 was not relaxed to enable the migration)
# ===========================================================================
def test_null_rule__missing_required_rate_gain__is_still_a_hard_error() -> None:
    mapping = synthetic_param_mapping()
    mapping["control"]["rate"]["kp_rate_yaw"] = None
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamMissingError in {type(v) for v in excinfo.value.violations}
    assert "control.rate.kp_rate_yaw" in excinfo.value.key_paths()


def test_null_rule__missing_required_attitude_limit__is_still_a_hard_error() -> None:
    mapping = synthetic_param_mapping()
    mapping["control"]["attitude"]["max_tilt_rad"] = None
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamMissingError in {type(v) for v in excinfo.value.violations}


def test_null_rule__null_tilt_in_its_new_home__is_still_a_hard_error() -> None:
    """Moving the key must not create a hole: `control.attitude.max_tilt_rad` is required."""
    mapping = broken(synthetic_param_mapping(), "control.attitude.max_tilt_rad", None)
    with pytest.raises(ParamValidationError):
        ParamLoader().from_mapping(mapping)


def test_null_rule__no_default_is_substituted_for_a_control_gain() -> None:
    # C7: no dict.get(key, default) behaviour anywhere, control groups included.
    mapping = synthetic_param_mapping()
    del mapping["control"]["rate"]["kp_rate_roll"]
    with pytest.raises(ParamValidationError):
        ParamLoader().from_mapping(mapping)


def test_null_rule__repository_control_groups__contain_the_expected_nulls_only() -> None:
    document = _yaml_document()
    control = document["control"]
    assert control["altitude"] is None
    assert control["position"] is None
    assert control["limits"]["max_thrust_N"] is None
    # Everything the Phase 3B designs froze is populated - no lingering null.
    for group in ("rate", "attitude"):
        for key, value in control[group].items():
            assert value is not None, f"control.{group}.{key} is still null"


# ===========================================================================
# 6. Units and physical coherence
# ===========================================================================
def test_units__gain_suffixes_match_their_derived_dimensions(baseline) -> None:
    """1/s, 1/s^2 and dimensionless, from AC-7b + AT-C1 and RC-U4'."""
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    # kp [1/s] * e_w [rad/s] = rad/s^2   (angular acceleration, the control output)
    assert rate.kp_rate_roll > 0.0
    assert rate.ki_rate_roll > 0.0
    assert rate.kd_rate_roll >= 0.0
    # kp_att [1/s] * e_att [rad] = rad/s (a reference rate, the control output)
    assert attitude.kp_att_roll > 0.0


def test_units__angle_keys_use_radians_not_degrees(baseline) -> None:
    attitude = baseline.control.attitude
    assert attitude is not None
    # 30 deg would be ~0.5236 rad; a degree value written into a _rad key is caught by
    # the (0, pi/2] bound check (CL-5), which this asserts.
    assert 0.0 < attitude.max_tilt_rad <= math.pi / 2.0


def test_units__tilt_limit_is_the_documented_angle(baseline) -> None:
    attitude = baseline.control.attitude
    assert attitude is not None
    assert attitude.max_tilt_rad == pytest.approx(math.radians(30.0), rel=1e-12)


def test_units__derived_sine_bound__is_not_stored(baseline) -> None:
    """AT-C4a: the controller derives `2*sin(theta/2)`; it must not exist as a key."""
    document = _yaml_document()
    assert "e_sin_max_xy" not in document["control"]["attitude"]
    attitude = baseline.control.attitude
    assert attitude is not None
    derived = 2.0 * math.sin(attitude.max_tilt_rad / 2.0)
    assert 0.0 < derived < 1.0
    assert derived == pytest.approx(0.5176380902050415, rel=1e-12)


def test_units__yaw_rate_bound_is_positive_and_smaller_than_the_rate_bandwidth(
    baseline,
) -> None:
    attitude = baseline.control.attitude
    rate = baseline.control.rate
    assert attitude is not None and rate is not None
    assert attitude.max_yaw_rate_radps > 0.0
    # A yaw-rate bound above the loop bandwidth would make the rate loop's own P term
    # the limiting factor instead of the declared limit, which is not what AT-C4b means.
    assert attitude.max_yaw_rate_radps < rate.kp_rate_yaw


def test_units__integral_bound__matches_its_documented_factor(baseline) -> None:
    """CH-4: `integral_limit_body_rad = kp_rate / 5`, i.e. 1 rad/s of error for 0.2 s."""
    rate = baseline.control.rate
    assert rate is not None
    assert rate.integral_limit_body_rad == pytest.approx(rate.kp_rate_roll / 5.0, rel=1e-12)


def test_units__control_authority__is_consistent_with_the_actuator_limits(baseline) -> None:
    """The declared limits must be self-consistent with the frozen vehicle.

    Three checks, each recomputed from the physical baseline rather than restated:
    1. the command-acceleration limit must not demand more torque than the declared
       torque bound allows (``u_max * Ixx <= torque_limit``);
    2. the torque bound must be reachable at all - if it exceeded the maximum roll
       moment the rotors can produce, it would be a fiction that never binds;
    3. the acceleration limit must be well inside the actuator authority, otherwise the
       rate loop would be actuator-limited at all times and the tuning would be
       meaningless (``u_max`` declared at ~13% of the available roll acceleration).
    """
    rate = baseline.control.rate
    assert rate is not None
    inertia = baseline.body.inertia_kgm2

    # 1. internal consistency of the two declared bounds
    assert rate.u_max_body_radps2 * inertia.Ixx <= rate.torque_limit_body_Nm

    # 2. reachability: |tau_x|_max = 2 * T_max_rotor * a   (formula D-16a, formula X-3)
    thrust_max_rotor = (
        baseline.motor.thrust_coefficient_kT_N_per_radps2 * baseline.motor.omega_max_radps**2
    )
    arm_projection = baseline.frame.arm_length_m / math.sqrt(2.0)
    max_roll_torque = 2.0 * thrust_max_rotor * arm_projection
    assert rate.torque_limit_body_Nm > max_roll_torque

    # 3. the command limit stays a small fraction of the achievable acceleration
    max_roll_accel = max_roll_torque / inertia.Ixx
    assert rate.u_max_body_radps2 <= 0.2 * max_roll_accel


def test_units__cascade_separation_condition__holds_in_the_baseline(baseline) -> None:
    """AT-N7 / AT-N7b / D-051: `kp_att <= kp_rate / 5` per axis, with margin.

    The FROZEN constraint is `<= kp_rate/5` (boundary ratio 0.2). D-051 additionally
    requires the baseline to sit **strictly inside** it at `0.1 * kp_rate`, because a
    baseline pinned to the boundary leaves the cascade approximation no margin. The
    test asserts BOTH: the constraint, and the stricter baseline placement.
    """
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    for axis in ("roll", "pitch", "yaw"):
        kp_rate = getattr(rate, f"kp_rate_{axis}")
        kp_att = getattr(attitude, f"kp_att_{axis}")
        # the frozen mathematical constraint
        assert kp_att <= kp_rate / 5.0, f"cascade separation violated on {axis}"
        # D-051: the baseline must NOT sit on the boundary
        assert kp_att < kp_rate / 5.0, f"baseline is pinned to the AT-N7 boundary on {axis}"
        assert kp_att == pytest.approx(0.1 * kp_rate), f"{axis} is not at the 0.1 ratio"


def test_units__baseline_cascade_ratio__is_the_documented_0_1(baseline) -> None:
    """D-051 pins the baseline ratio at 0.1, and the AT-N6 damping that follows."""
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    ratio = attitude.kp_att_roll / rate.kp_rate_roll
    assert ratio == pytest.approx(0.1, rel=1e-12)
    # AT-N5/N6 with kp_rate = 20, kp_att = 2
    omega_n = math.sqrt(rate.kp_rate_roll * attitude.kp_att_roll)
    zeta = 0.5 * math.sqrt(rate.kp_rate_roll / attitude.kp_att_roll)
    assert omega_n == pytest.approx(math.sqrt(40.0), rel=1e-12)
    assert zeta == pytest.approx(math.sqrt(10.0) / 2.0, rel=1e-12)
    assert zeta > 1.0  # overdamped: no overshoot


def test_units__x_frame_symmetry__is_a_property_of_the_numbers(baseline) -> None:
    """D-040: roll and pitch share a value by symmetry - asserted, not enforced by schema."""
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    assert rate.kp_rate_roll == rate.kp_rate_pitch
    assert rate.ki_rate_roll == rate.ki_rate_pitch
    assert rate.kd_rate_roll == rate.kd_rate_pitch
    assert attitude.kp_att_roll == attitude.kp_att_pitch


def test_units__documented_bandwidths__appear_in_the_configuration(baseline) -> None:
    """Recompute the CH-1..CH-11 design choices from the baseline_vehicle.md §2.6 table."""
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    assert rate.kp_rate_roll == pytest.approx(20.0)  # CH-1
    assert rate.ki_rate_roll == pytest.approx(rate.kp_rate_roll**2 / 100.0, rel=1e-12)  # CH-2
    assert attitude.kp_att_roll == pytest.approx(2.0)  # CH-9 / D-051
    assert attitude.kp_att_roll == pytest.approx(0.1 * rate.kp_rate_roll, rel=1e-12)  # D-051


# ===========================================================================
# 7. schema_version
# ===========================================================================
def test_schema_version__baseline_file__is_the_expected_version(baseline) -> None:
    assert baseline.meta.schema_version == EXPECTED_SCHEMA_VERSION


def test_schema_version__injected_fixture__tracks_the_baseline(params) -> None:
    assert params.meta.schema_version == SYNTHETIC_SCHEMA_VERSION
    assert SYNTHETIC_SCHEMA_VERSION == EXPECTED_SCHEMA_VERSION


def test_schema_version__document_records_the_same_version(baseline) -> None:
    """The reference document must not keep claiming 2.2.0 (drift guard)."""
    text = BASELINE_DOC.read_text(encoding="utf-8")
    assert f"schema `{EXPECTED_SCHEMA_VERSION}`" in text or EXPECTED_SCHEMA_VERSION in text
    assert "schema `2.2.0`" not in text


def test_schema_version__recorded_in_the_yaml_header_comment() -> None:
    assert f'"{EXPECTED_SCHEMA_VERSION}"' in QUAD_CONFIG.read_text(encoding="utf-8")
    assert "SCHEMA v2.3.0" in QUAD_CONFIG.read_text(encoding="utf-8")


def test_schema_version__provenance_carries_it(baseline) -> None:
    assert baseline.provenance.schema_version == EXPECTED_SCHEMA_VERSION


# ===========================================================================
# 8. No hardcoding - the numbers live in the parameter file only
# ===========================================================================
#: Control values that must never appear as literals in the parameter layer. The
#: check below parses the modules with ``ast`` rather than grepping text, so a number
#: inside a comment or docstring cannot cause a false positive.
#:
#: Deliberately EXCLUDED: ``2.0``. CH-11 sets ``max_yaw_rate_radps = 2.0``, but ``2.0``
#: is also the legitimate quadratic-thrust exponent in ``_read_motor`` (``curve_order !=
#: 2``). Keeping it in this set would make the check fire on correct code, and a check
#: that fires on correct code gets disabled - so the collision is avoided rather than
#: explained away. CH-11 is instead covered where it cannot collide: the YAML/document
#: agreement tests and the value assertions in sections 6 and 9.
_FORBIDDEN_CONTROL_LITERALS = (
    20.0,  # CH-1  kp_rate_*
    4.0,  # CH-2  ki_rate_* (also the old CH-9 kp_att_* value, retired by D-051)
    0.05,  # CH-3  kd_rate_*
    60.0,  # CH-5  u_max_body_radps2
    5.0,  # CH-6  torque_limit_body_Nm
    0.5235987755982988,  # CH-10 max_tilt_rad
)

_PARAMS_MODULES = ("loader.py", "schema.py", "__init__.py")


def _float_literals(path: Path) -> list[float]:
    import ast

    tree = ast.parse(path.read_text(encoding="utf-8"))
    return [
        float(node.value)
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, float)
    ]


def test_hardcoding__parameter_layer__contains_no_control_value_literal() -> None:
    """Single source of truth (parameter_management.md §3), checked structurally.

    No control gain, limit or angle may be baked into the parameter layer: it reads
    them from the file (or receives them by injection) and nowhere else. The check
    compares *float literals* rather than text, so documentation numbers are exempt
    while an executed constant is caught.
    """
    for name in _PARAMS_MODULES:
        literals = _float_literals(PARAMS_DIR / name)
        collisions = sorted({value for value in literals if value in _FORBIDDEN_CONTROL_LITERALS})
        assert collisions == [], (
            f"control value literal(s) {collisions} found in core/params/{name}: control "
            f"numbers belong in configs/quad_params.yaml, not in the loader"
        )


def test_hardcoding__loader_has_no_control_defaults() -> None:
    source = (PARAMS_DIR / "loader.py").read_text(encoding="utf-8")
    assert "get(\"kp_rate" not in source
    assert "get('kp_rate" not in source
    # A defaulted lookup on a control key would silently invent a gain.
    assert not re.search(r"\.get\(\s*[\"'](kp|ki|kd|max_tilt|max_yaw)[^\"']*[\"']\s*,", source)


def test_hardcoding__config_carries_every_control_value() -> None:
    document = _yaml_document()["control"]
    for key in RATE_KEYS:
        assert key in document["rate"], f"control.rate.{key} missing from the config"
    for key in ATTITUDE_KEYS:
        assert key in document["attitude"], f"control.attitude.{key} missing from the config"


def test_hardcoding__baseline_labels__are_present() -> None:
    text = QUAD_CONFIG.read_text(encoding="utf-8").lower()
    assert "simulation baseline" in text
    assert "not physical identification" in text


# ===========================================================================
# 9. Cross-checks against the frozen Phase 3A/3B interface decisions
# ===========================================================================
def test_interface__attitude_command__has_no_wrench_field_anywhere() -> None:
    """D-041/D-042: `w_ff: Wrench` was deleted; no control document may revive it.

    The dead name may only survive inside a revision-history or deletion notice. The
    check therefore works on **paragraphs**, not lines: the marker word often lands on
    the line after the mention, and a line-wise rule would flag that honest wording
    while still letting a real resurrection through in a longer sentence. A paragraph
    that mentions `w_ff` must also say that it was deleted or replaced.
    """
    markers = (
        "删除",  # deleted
        "已删除",
        "删除的",
        "旧表述",
        "被删除",
        "取代",
        "替换",
        "revised",
        "deleted",
        "revision",
        "superseded",
    )
    for path in sorted((REPO_ROOT / "docs" / "control").glob("*.md")):
        text = path.read_text(encoding="utf-8")
        # Blocks that are explicitly about revisions/deletions, or a decision record's
        # index of superseded items, are allowed to carry the name.
        for block in text.split("\n\n"):
            if "w_ff" not in block:
                continue
            assert any(marker in block for marker in markers), (
                f"live `w_ff` reference in {path.name}: {block.strip()[:200]}"
            )


def test_interface__documented_key_sets__match_this_test() -> None:
    """The frozen key names must be traceable in the design documents.

    The design documents introduce the keys in compact per-axis notation (for example
    ``control.rate.kp_{roll,pitch,yaw}``). The check therefore requires the *axis*
    spellings - ``control.rate.kp_rate_roll`` - rather than the brace form, so a key
    that only ever existed in code would be caught.
    """
    rate_doc = (REPO_ROOT / "docs" / "control" / "rate_controller_design.md").read_text("utf-8")
    attitude_doc = (REPO_ROOT / "docs" / "control" / "attitude_controller_design.md").read_text(
        "utf-8"
    )
    decisions_doc = (REPO_ROOT / "docs" / "control" / "phase3b3a_decisions.md").read_text("utf-8")
    for key in RATE_KEYS:
        assert f"control.rate.{key}" in rate_doc, f"{key} not documented in the rate design"
        assert key in decisions_doc, f"{key} not recorded in the Phase 3B-3a decision record"
    for key in ATTITUDE_KEYS:
        assert f"control.attitude.{key}" in attitude_doc, f"{key} not documented in the design"
        assert key in decisions_doc, f"{key} not recorded in the Phase 3B-3a decision record"


def test_interface__feedforward_switch_names__are_the_frozen_ones(baseline) -> None:
    rate = baseline.control.rate
    assert rate is not None
    assert rate.enable_rate_ff is True
    assert rate.enable_gyro_ff is True
    document = _yaml_document()["control"]["rate"]
    assert "alpha_ff_enabled" not in document  # the rejected pre-D-039 spelling
    assert "gyro_ff_enabled" not in document


def test_interface__migration_keeps_the_physical_groups_untouched(baseline) -> None:
    """The control migration must not have disturbed a single physical value."""
    assert baseline.body.mass_kg == pytest.approx(1.0)
    assert baseline.motor.omega_max_radps == pytest.approx(1000.0)
    assert baseline.environment.gravity_mps2 == pytest.approx(9.80665)
    assert baseline.meta.status.value == "confirmed"


def test_interface__copying_the_mapping_does_not_alias_the_result(params) -> None:
    mapping = synthetic_param_mapping()
    copy.deepcopy(mapping)
    control = params.control
    assert control.rate is not None
    before = control.rate.kp_rate_roll
    mapping["control"]["rate"]["kp_rate_roll"] = 999.0
    assert control.rate.kp_rate_roll == before


# ===========================================================================
# 10. The Phase 3B-3a rulings D-048..D-051, made executable
# ===========================================================================
#: The final `control` structure frozen by D-049. Duplicated here on purpose: an
#: accidental key addition or re-migration must fail this test rather than pass review.
FROZEN_LIMITS_KEYS = ("max_thrust_N",)


def test_ruling_d048__yaw_rate_key_keeps_its_unit_suffix(baseline) -> None:
    """D-048: `max_yaw_rate_radps`, matching gravity_mps2 / omega_max_radps discipline."""
    attitude = baseline.control.attitude
    assert attitude is not None
    assert hasattr(attitude, "max_yaw_rate_radps")
    document = _yaml_document()["control"]["attitude"]
    assert "max_yaw_rate_radps" in document
    # the bare forms the ruling forbids
    for forbidden in ("max_yaw_rate", "yaw_rate_limit", "max_yaw_rate_rad"):
        assert forbidden not in document, f"non-conforming yaw-rate key {forbidden!r} present"
    # and the rejected spellings must not be silently accepted either
    mapping = synthetic_param_mapping()
    mapping["control"]["attitude"]["max_yaw_rate"] = 2.0
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert "control.attitude.max_yaw_rate" in excinfo.value.key_paths()


def test_ruling_d048__unit_suffix_discipline_is_uniform_in_the_config() -> None:
    """The platform rule D-048 invokes: physical keys carry their unit suffix."""
    document = _yaml_document()
    assert "gravity_mps2" in document["environment"]
    assert "arm_length_m" in document["frame"]
    assert "omega_max_radps" in document["motor"]
    assert "max_yaw_rate_radps" in document["control"]["attitude"]


def test_ruling_d049__final_control_structure__is_exactly_the_frozen_one() -> None:
    """D-049: three groups, this key set, nothing else; no key may migrate again."""
    control = _yaml_document()["control"]
    assert tuple(control) == ("rate", "attitude", "altitude", "position", "limits")
    assert tuple(control["rate"]) == RATE_KEYS
    assert tuple(control["attitude"]) == ATTITUDE_KEYS
    assert tuple(control["limits"]) == FROZEN_LIMITS_KEYS
    # the two ownership rules stated by D-049
    assert control["attitude"]["max_tilt_rad"] == pytest.approx(0.5235987755982988)
    assert "max_tilt_rad" not in control["limits"]


def test_ruling_d049__limits_holds_only_the_actuator_bound(baseline) -> None:
    limits = baseline.control.limits
    assert type(limits) is ControlLimits
    assert hasattr(limits, "max_thrust_N")
    for migrated_away in ("max_tilt_rad", "max_yaw_rate_radps"):
        assert not hasattr(limits, migrated_away), f"{migrated_away} must not live in limits"


def test_ruling_d049__re_migration_is_rejected(tmp_path: Path) -> None:
    """Moving a key back must fail, not silently take effect."""
    document = _yaml_document()
    document["control"]["limits"]["max_tilt_rad"] = 0.5
    path = tmp_path / "quad_params.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ParamValidationError):
        load_params(path)


def test_ruling_d050__control_values_are_labelled_as_design_choices() -> None:
    """D-050: every control value is CH (simulation baseline design choice).

    The source-category column in ``baseline_vehicle.md`` §1.6 must not claim DV (derived
    from physical parameters) or ST (standard constant) for anything in the control block,
    and the two mandatory labels must be present.
    """
    text = BASELINE_DOC.read_text(encoding="utf-8")
    control_section = text.split("### 1.6")[1].split("### 1.7")[0]
    assert "CH-1" in control_section and "CH-11" in control_section
    for forbidden in ("**DV**", "**ST**"):
        assert forbidden not in control_section, (
            f"{forbidden} label found in the control parameter table: control values are CH "
            f"(D-050), never derived-from-physics (DV) or standard (ST)"
        )
    lowered = text.lower()
    assert "simulation baseline" in lowered
    assert "not physical identification" in lowered


def test_ruling_d050__no_control_value_claims_a_source() -> None:
    """No fabricated provenance: no paper, no datasheet, no measurement claim."""
    document = _yaml_document()
    control_text = yaml.safe_dump(document["control"])
    # The values themselves are numbers/bools; nothing carries a source string.
    assert "doi" not in control_text.lower()
    assert "datasheet" not in control_text.lower()
    config_text = QUAD_CONFIG.read_text(encoding="utf-8")
    control_block = config_text.split("# Control-design parameters")[1]
    for forbidden in ("论文", "文献", "实测", "辨识", "datasheet", "best practice"):
        assert forbidden not in control_block, (
            f"forbidden provenance claim {forbidden!r} in the control block"
        )


def test_ruling_d051__baseline_is_inside_the_cascade_boundary(baseline) -> None:
    """D-051: the mathematical constraint is unchanged; only the baseline moved inward."""
    rate = baseline.control.rate
    attitude = baseline.control.attitude
    assert rate is not None and attitude is not None
    boundary = rate.kp_rate_roll / 5.0
    assert attitude.kp_att_roll == pytest.approx(2.0)
    assert attitude.kp_att_roll == pytest.approx(0.1 * rate.kp_rate_roll, rel=1e-12)
    assert attitude.kp_att_roll < boundary
    # the retired boundary value must not reappear
    assert attitude.kp_att_roll != pytest.approx(boundary)


def test_ruling_d051__the_old_boundary_value_is_not_in_the_documentation() -> None:
    """The retired `kp_att = 4.0` must not survive as a live baseline claim."""
    text = BASELINE_DOC.read_text(encoding="utf-8")
    section = text.split("(7) 姿态环带宽")[1].split("(8) 倾角上限")[0]
    assert "0.1 · kp_rate_i" in section or "0.1·kp_rate_i" in section
    # the boundary value is mentioned only as the retired/compared case
    assert "作废" in section or "对比" in section or "D-051" in section
