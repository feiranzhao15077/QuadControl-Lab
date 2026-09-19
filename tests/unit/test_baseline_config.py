"""Baseline configuration freeze tests (Phase 2.6).

WHY THIS FILE EXISTS
--------------------
`docs/reference/baseline_vehicle.md` documents a *simulation baseline* and derives
every non-chosen number from a formula. Documentation drifts away from
configuration silently, so this file makes the documented properties **executable**:

* the eight required physical parameters are present and non-null;
* the four declared design targets are hit **exactly**
  (omega_hover = 500 rad/s, TWR = 4.0, rho_TQ = 0.02 m, u_hover = 0.5);
* the inertia tensor is **recomputed here** from the documented mass-distribution
  model, so the numbers in the document cannot drift from the numbers in the config;
* the required labels ("simulation baseline", "not physical identification") are
  actually present in the configuration file;
* the SHA-256 recorded in the baseline document matches the file on disk, so a
  value change without a documentation/hash update fails loudly.

MATHEMATICAL BASIS
------------------
* X-3/X-4  rotor projection a = L/sqrt(2), |r_i| = L
* X-16/D-22 hover speed omega_hover = sqrt(m g / (N kT))
* M-9      TWR = T_max / (m g) = (omega_max / omega_hover)^2
* M-7      rho_TQ = kQ / kT   (unit of length)
* M-15     u_hover = (omega_hover - omega_min) / (omega_max - omega_min)
* D-1/D-11 inertia tensor and the CoM-form Euler equation
* V1-V14   parameter validation rules, incl. V5 (inertia) and V11 (self-consistency)
"""

from __future__ import annotations

import hashlib
import re
from pathlib import Path

import numpy as np
import pytest

from core.dynamics import hover_collective_thrust_N
from core.mixer import AllocationResult, Wrench, allocate
from core.motor import (
    hover_command,
    hover_rotor_speed_squared_radps2,
    max_collective_thrust_N,
    rotor_forces,
    thrust_to_weight_ratio,
    torque_to_thrust_ratio_m,
)
from core.params import ParamLoader, ParamStatus, load_params

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
QUAD_CONFIG = REPO_ROOT / "configs" / "quad_params.yaml"
BASELINE_DOC = REPO_ROOT / "docs" / "reference" / "baseline_vehicle.md"

# ---------------------------------------------------------------------------
# Declared design targets of the baseline (see baseline_vehicle.md section 2)
# ---------------------------------------------------------------------------
DESIGN_MASS_KG = 1.0
DESIGN_ARM_LENGTH_M = 0.25
DESIGN_HOVER_SPEED_RADPS = 500.0
DESIGN_THRUST_TO_WEIGHT = 4.0
DESIGN_TORQUE_TO_THRUST_RATIO_M = 0.02
# mass distribution used for the inertia derivation
ROTOR_ASSEMBLY_MASS_KG = 0.05
BODY_MASS_KG = 0.80
BODY_RADIUS_M = 0.07
BODY_HEIGHT_M = 0.04
#: standard gravity (CGPM 1901 / ISO 80000-3) - a standard value, not a measurement
STANDARD_GRAVITY_MPS2 = 9.80665


@pytest.fixture(scope="module")
def baseline():
    """The repository baseline, loaded through the sanctioned loader (C1)."""
    return load_params(QUAD_CONFIG)


# ---------------------------------------------------------------------------
# It loads, and it is the frozen baseline
# ---------------------------------------------------------------------------
def test_baseline__loads__and_is_confirmed(baseline) -> None:
    assert baseline.meta.status is ParamStatus.CONFIRMED
    # Schema 2.3.0 (Phase 3B-3a) typed and populated the control groups. The physical
    # values did not move; the exact version is asserted in test_control_params.py.
    assert baseline.meta.schema_version == "2.4.0"


def test_baseline__schema_version__reflects_the_control_migration(baseline) -> None:
    # Phase 2.6 changed VALUES only, which left the version at 2.2.0. Phase 3B-3a moved
    # max_tilt_rad and typed the control groups - a breaking KEY change - so 2.3.0 is
    # required (parameter_management.md §4.2 / §8).
    assert baseline.meta.schema_version == "2.4.0"


@pytest.mark.parametrize(
    "path",
    [
        "body.mass_kg",
        "body.inertia_kgm2.Ixx",
        "frame.arm_length_m",
        "environment.gravity_mps2",
        "motor.thrust_coefficient_kT_N_per_radps2",
        "motor.torque_coefficient_kQ_Nm_per_radps2",
        "motor.omega_min_radps",
        "motor.omega_max_radps",
    ],
)
def test_baseline__required_parameter__is_populated(baseline, path: str) -> None:
    # The eight parameters the Phase 2.6 directive requires, plus inertia.
    node = baseline
    for part in path.split("."):
        node = getattr(node, part)
    assert node is not None
    assert isinstance(node, (int, float))


def test_baseline__physical_groups__contain_no_null() -> None:
    """Drift guard: no `null` may reappear under a physical group.

    `null` is a hard error (V1), so if this ever fails the loader is already
    rejecting the file - but the failure message there is a long violation list,
    whereas here it points straight at the offending key path.
    """
    import yaml

    document = yaml.safe_load(QUAD_CONFIG.read_text(encoding="utf-8"))
    offenders: list[str] = []

    def walk(node: object, path: str) -> None:
        if isinstance(node, dict):
            for key, value in node.items():
                walk(value, f"{path}.{key}" if path else str(key))
        elif isinstance(node, list):
            for index, value in enumerate(node):
                walk(value, f"{path}[{index}]")
        elif node is None and not path.startswith("meta."):
            offenders.append(path)

    walk(document, "")
    # Legitimately null: control gains (Phase 3, not a vehicle property), the
    # derived mixing matrix (parameter_management.md §6), and the higher-order
    # thrust coefficients (must be null for the quadratic baseline).
    allowed_null = {
        "mixer.mixing_matrix",
        "motor.thrust_curve_coefficients",
    }
    unexpected = [
        item for item in offenders if not item.startswith("control.") and item not in allowed_null
    ]
    assert unexpected == []


# ---------------------------------------------------------------------------
# The four declared design targets - hit EXACTLY
# ---------------------------------------------------------------------------
def test_baseline__hover_rotor_speed__equals_the_design_target(baseline) -> None:
    from core.motor import hover_rotor_speed_radps

    assert float(hover_rotor_speed_radps(baseline)) == pytest.approx(
        DESIGN_HOVER_SPEED_RADPS, rel=1e-15
    )


def test_baseline__hover_rotor_speed_squared__is_the_expected_round_number(baseline) -> None:
    expected = DESIGN_HOVER_SPEED_RADPS**2
    assert hover_rotor_speed_squared_radps2(baseline) == pytest.approx(expected, rel=1e-15)


def test_baseline__thrust_to_weight_ratio__equals_the_design_target(baseline) -> None:
    assert thrust_to_weight_ratio(baseline) == pytest.approx(DESIGN_THRUST_TO_WEIGHT, rel=1e-15)


def test_baseline__thrust_to_weight_ratio__equals_the_speed_ratio_squared(baseline) -> None:
    # M-9 with the hover equilibrium: TWR = (omega_max / omega_hover)^2
    ratio = (baseline.motor.omega_max_radps / DESIGN_HOVER_SPEED_RADPS) ** 2
    assert thrust_to_weight_ratio(baseline) == pytest.approx(ratio, rel=1e-12)


def test_baseline__torque_to_thrust_ratio__equals_the_design_target(baseline) -> None:
    assert torque_to_thrust_ratio_m(baseline) == pytest.approx(
        DESIGN_TORQUE_TO_THRUST_RATIO_M, rel=1e-15
    )


def test_baseline__hover_command__equals_the_design_target(baseline) -> None:
    assert hover_command(baseline) == pytest.approx(0.5, rel=1e-15)


# ---------------------------------------------------------------------------
# The derivations are reproducible: recompute kT and kQ from the design inputs
# ---------------------------------------------------------------------------
def test_baseline__thrust_coefficient__matches_its_derivation(baseline) -> None:
    # kT = m g / (N * omega_hover^2)
    expected = (
        DESIGN_MASS_KG
        * STANDARD_GRAVITY_MPS2
        / (baseline.frame.rotor_count * DESIGN_HOVER_SPEED_RADPS**2)
    )
    assert baseline.motor.thrust_coefficient_kT_N_per_radps2 == pytest.approx(expected, rel=1e-15)


def test_baseline__torque_coefficient__matches_its_derivation(baseline) -> None:
    # kQ = rho_TQ * kT
    expected = DESIGN_TORQUE_TO_THRUST_RATIO_M * baseline.motor.thrust_coefficient_kT_N_per_radps2
    assert baseline.motor.torque_coefficient_kQ_Nm_per_radps2 == pytest.approx(expected, rel=1e-15)


def test_baseline__inertia__matches_the_documented_mass_distribution(baseline) -> None:
    """Recompute the whole point-mass + cylinder model from baseline_vehicle.md §2.2.

    This is the important one: it means the documented derivation is verified by
    code rather than merely asserted in prose.
    """
    arm_length = baseline.frame.arm_length_m
    a = arm_length / np.sqrt(2.0)  # formula X-3
    rotor_mass = ROTOR_ASSEMBLY_MASS_KG

    expected_ixx = 4.0 * rotor_mass * a**2 + (BODY_MASS_KG / 12.0) * (
        3.0 * BODY_RADIUS_M**2 + BODY_HEIGHT_M**2
    )
    expected_izz = 8.0 * rotor_mass * a**2 + 0.5 * BODY_MASS_KG * BODY_RADIUS_M**2

    assert baseline.body.inertia_kgm2.Ixx == pytest.approx(expected_ixx, rel=1e-5)
    assert baseline.body.inertia_kgm2.Iyy == pytest.approx(expected_ixx, rel=1e-5)
    assert baseline.body.inertia_kgm2.Izz == pytest.approx(expected_izz, rel=1e-5)


def test_baseline__mass_distribution__adds_up_to_the_total_mass(baseline) -> None:
    assert pytest.approx(baseline.body.mass_kg) == 4 * ROTOR_ASSEMBLY_MASS_KG + BODY_MASS_KG


def test_baseline__inertia_products__are_zero_by_construction(baseline) -> None:
    products = baseline.body.inertia_products_kgm2
    assert (products.Ixy, products.Ixz, products.Iyz) == (0.0, 0.0, 0.0)


def test_baseline__inertia__satisfies_the_triangle_inequality(baseline) -> None:
    inertia = baseline.body.inertia_kgm2
    assert inertia.Ixx + inertia.Iyy >= inertia.Izz
    assert inertia.Iyy + inertia.Izz >= inertia.Ixx
    assert inertia.Izz + inertia.Ixx >= inertia.Iyy


def test_baseline__yaw_inertia__is_roughly_twice_the_roll_inertia(baseline) -> None:
    # A planar X frame concentrates rotor mass in the x-y plane, so Izz ~ 2 Ixx.
    ratio = baseline.body.inertia_kgm2.Izz / baseline.body.inertia_kgm2.Ixx
    assert 1.5 < ratio < 2.5


# ---------------------------------------------------------------------------
# Geometry: the arm-length definition is a documented trap
# ---------------------------------------------------------------------------
def test_baseline__arm_length__is_axis_to_origin_not_diagonal_spacing(baseline) -> None:
    from core.mixer import rotor_positions_body_m

    positions = rotor_positions_body_m(baseline)
    for position in positions:
        assert np.linalg.norm(position[:2]) == pytest.approx(baseline.frame.arm_length_m)


def test_baseline__diagonal_motor_spacing__is_twice_the_arm_length(baseline) -> None:
    from core.mixer import rotor_positions_body_m

    positions = rotor_positions_body_m(baseline)
    diagonal = np.linalg.norm(positions[0][:2] - positions[2][:2])
    assert diagonal == pytest.approx(2.0 * baseline.frame.arm_length_m)


def test_baseline__rotor_plane__contains_the_centre_of_mass(baseline) -> None:
    assert baseline.frame.rotor_plane_offset_body_m == 0.0


# ---------------------------------------------------------------------------
# The freeze is coherent with the frozen v1 modelling assumptions
# ---------------------------------------------------------------------------
def test_baseline__motor__is_quasi_static(baseline) -> None:
    assert baseline.motor.first_order_time_constant_s == 0.0


def test_baseline__centre_of_mass__is_at_the_body_origin(baseline) -> None:
    com = baseline.body.com_offset_body_m
    assert (com.x, com.y, com.z) == (0.0, 0.0, 0.0)


def test_baseline__aerodynamics__are_disabled(baseline) -> None:
    environment = baseline.environment
    assert environment.air_density_kgpm3 == 0.0
    assert environment.ground_effect_enabled is False
    assert (
        environment.wind_velocity_world_mps.x,
        environment.wind_velocity_world_mps.y,
        environment.wind_velocity_world_mps.z,
    ) == (0.0, 0.0, 0.0)


def test_baseline__state_feedback__is_ideal(baseline) -> None:
    # A-12: the controller sees ground truth. Every closed-loop result must say so.
    assert baseline.estimation.estimator == "ideal"
    assert baseline.estimation.imu_gyro_noise_std_radps == 0.0


def test_baseline__omega_min__is_the_physical_minimum_not_an_idle_floor(baseline) -> None:
    assert baseline.motor.omega_min_radps == 0.0


# ---------------------------------------------------------------------------
# End-to-end: the baseline actually works in the frozen physics core
# ---------------------------------------------------------------------------
def test_baseline__hover_thrust__equals_the_weight(baseline) -> None:
    assert hover_collective_thrust_N(baseline) == pytest.approx(
        baseline.body.mass_kg * baseline.environment.gravity_mps2
    )


def test_baseline__hover__allocation_is_exact_and_triggers_no_scaling(baseline) -> None:
    wrench = Wrench(total_thrust_N=hover_collective_thrust_N(baseline), torque_body_Nm=np.zeros(3))
    outcome = allocate(requested_wrench=wrench, params=baseline)
    assert isinstance(outcome, AllocationResult)
    assert outcome.status == "exact"
    assert outcome.alpha == 1.0
    assert outcome.violation_index == ()


def test_baseline__hover__gives_equal_rotor_speeds(baseline) -> None:
    wrench = Wrench(total_thrust_N=hover_collective_thrust_N(baseline), torque_body_Nm=np.zeros(3))
    outcome = allocate(requested_wrench=wrench, params=baseline)
    assert isinstance(outcome, AllocationResult)
    speeds = outcome.rotor_speed_squared_radps2
    assert np.allclose(speeds, DESIGN_HOVER_SPEED_RADPS**2, rtol=1e-12)


def test_baseline__hover__is_not_flagged_as_saturated(baseline) -> None:
    wrench = Wrench(total_thrust_N=hover_collective_thrust_N(baseline), torque_body_Nm=np.zeros(3))
    outcome = allocate(requested_wrench=wrench, params=baseline)
    assert isinstance(outcome, AllocationResult)
    forces = rotor_forces(outcome.rotor_speed_squared_radps2, baseline)
    assert not forces.is_saturated


def test_baseline__max_thrust__is_the_design_ratio_times_the_weight(baseline) -> None:
    weight = baseline.body.mass_kg * baseline.environment.gravity_mps2
    assert max_collective_thrust_N(baseline) == pytest.approx(
        DESIGN_THRUST_TO_WEIGHT * weight, rel=1e-14
    )


# ---------------------------------------------------------------------------
# The required labels and the recorded hash are enforced, not just written
# ---------------------------------------------------------------------------
def test_baseline_config__carries_the_simulation_baseline_label() -> None:
    text = QUAD_CONFIG.read_text(encoding="utf-8").lower()
    assert "simulation baseline" in text


def test_baseline_config__carries_the_not_physical_identification_label() -> None:
    text = QUAD_CONFIG.read_text(encoding="utf-8").lower()
    assert "not physical identification" in text


def test_baseline_document__carries_both_required_labels() -> None:
    text = BASELINE_DOC.read_text(encoding="utf-8").lower()
    assert "simulation baseline" in text
    assert "not physical identification" in text


def test_baseline_document__records_the_current_config_hash() -> None:
    """Freeze guard: changing a value without updating the document fails here.

    baseline_vehicle.md §4 records the SHA-256 that experiments must cite (SEP-3).
    If the config is edited without re-recording the hash, the recorded baseline
    would silently stop describing the file.
    """
    recorded = re.findall(r"\b[0-9a-f]{64}\b", BASELINE_DOC.read_text(encoding="utf-8"))
    assert recorded, "no SHA-256 found in the baseline document"
    actual = hashlib.sha256(QUAD_CONFIG.read_bytes()).hexdigest()
    assert actual in recorded, (
        f"configs/quad_params.yaml hash {actual} is not recorded in "
        f"{BASELINE_DOC.name}; update §4 of the document when changing a value"
    )


def test_baseline_document__records_the_simulation_params_hash() -> None:
    recorded = re.findall(r"\b[0-9a-f]{64}\b", BASELINE_DOC.read_text(encoding="utf-8"))
    actual = hashlib.sha256(
        (REPO_ROOT / "configs" / "simulation_params.yaml").read_bytes()
    ).hexdigest()
    assert actual in recorded


def test_baseline__loader__produces_the_same_object_as_the_injection_path() -> None:
    # C8: the file-backed path and the in-memory path must agree on validation.
    from tests.fixtures import synthetic_param_mapping

    injected = ParamLoader().from_mapping(synthetic_param_mapping())
    assert injected.body.mass_kg == baseline_value("body.mass_kg")
    assert injected.motor.first_order_time_constant_s == baseline_value(
        "motor.first_order_time_constant_s"
    )


def baseline_value(path: str):
    """Fetch a dotted value from the repository baseline (small test helper)."""
    node = load_params(QUAD_CONFIG)
    for part in path.split("."):
        node = getattr(node, part)
    return node
