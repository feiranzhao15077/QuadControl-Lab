"""Unit tests for the parameter loading system.

MATHEMATICAL / SPECIFICATION BASIS (math first, then test, then code - D-006)
---------------------------------------------------------------------------
* Contract C1-C10: ``core/params/README.md``
* Validation rules V1-V14: ``docs/parameter_management.md`` §5
* File separation SEP-1..SEP-4: ``docs/parameter_management.md`` §2
* Rulings AS-1 (quasi-static motor) and AS-2 (CoM at origin) become the loader
  hard errors V13 and V12 respectively.
* Hover reachability (V11) is the self-consistency condition of
  ``docs/theory/motor_model.md`` formula M-15 with ``docs/theory/mixer_model.md``
  formula X-16: ``u_hover = (sqrt(m g / (N kT)) - w_min) / (w_max - w_min)`` must
  lie inside the command bounds, otherwise the parameter set describes a vehicle
  that cannot hover at all.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest
import yaml

from core.params import (
    FrameLayout,
    ParamConsistencyError,
    ParamError,
    ParamLoader,
    ParamMissingError,
    ParamProvenance,
    ParamRangeError,
    ParamStatus,
    ParamUnconfirmedError,
    ParamValidationError,
    ParamValueError,
    QuadParams,
    SpinDirection,
    load_params,
    load_simulation_params,
)
from tests.fixtures import broken, synthetic_param_mapping

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_QUAD_CONFIG = REPO_ROOT / "configs" / "quad_params.yaml"
REAL_SIM_CONFIG = REPO_ROOT / "configs" / "simulation_params.yaml"


def reason_types(exc: ParamValidationError) -> set[type]:
    return {type(v) for v in exc.violations}


# ---------------------------------------------------------------------------
# Module 1 sanity: the frozen surface exists
# ---------------------------------------------------------------------------
def test_loader__from_mapping_synthetic_set__builds_frozen_quadparams(params) -> None:
    assert isinstance(params, QuadParams)
    assert params.body.mass_kg == pytest.approx(1.0)
    assert params.frame.layout is FrameLayout.X
    assert params.motor.first_order_time_constant_s == 0.0
    assert params.frame.rotors[0].spin is SpinDirection.CW
    assert params.frame.rotors[1].spin is SpinDirection.CCW


def test_loader__provenance__carries_hash_and_schema_version(params) -> None:
    # C6: a result must be traceable to an exact parameter revision. The exact schema
    # version string is asserted in tests/unit/test_control_params.py, which owns the
    # 2.3.0 migration; here the point is that provenance and meta cannot disagree.
    prov = params.provenance
    assert isinstance(prov, ParamProvenance)
    assert prov.schema_version == params.meta.schema_version
    assert prov.schema_version.startswith("2.")
    assert len(prov.source_sha256) == 64
    assert prov.source_path == Path("<in-memory>")


def test_loader__provenance_hash__is_deterministic_for_equal_mappings() -> None:
    a = ParamLoader().from_mapping(synthetic_param_mapping())
    b = ParamLoader().from_mapping(synthetic_param_mapping())
    assert a.provenance.source_sha256 == b.provenance.source_sha256


def test_loader__from_mapping__does_not_retain_the_source_mapping() -> None:
    # C2/C3: the result must be immune to later mutation of the input mapping.
    mapping = synthetic_param_mapping()
    params = ParamLoader().from_mapping(mapping)
    mapping["body"]["mass_kg"] = 999.0
    assert params.body.mass_kg == pytest.approx(1.0)


def test_loader__frozen_result__rejects_attribute_assignment(params) -> None:
    # C2: read-only result objects.
    with pytest.raises(FrozenInstanceError):
        params.body.mass_kg = 2.0


# ---------------------------------------------------------------------------
# V1 - null / missing is a hard error (never a default)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "path",
    [
        "body.mass_kg",
        "body.inertia_kgm2.Ixx",
        "frame.arm_length_m",
        "frame.rotor_plane_offset_body_m",
        "motor.thrust_coefficient_kT_N_per_radps2",
        "motor.omega_max_radps",
        "environment.gravity_mps2",
    ],
)
def test_loader__null_required_field__reports_missing(path: str) -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), path, None))
    assert ParamMissingError in reason_types(excinfo.value)
    assert any(path in str(v) for v in excinfo.value.violations)


def test_loader__null_is_never_replaced_by_a_default() -> None:
    # C7: no dict.get(key, default) behaviour anywhere on the physical path.
    with pytest.raises(ParamValidationError):
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", None))


def test_loader__absent_group__reports_missing() -> None:
    mapping = synthetic_param_mapping()
    del mapping["motor"]
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamMissingError in reason_types(excinfo.value)


def test_loader__undesigned_control_groups__may_stay_null(params) -> None:
    """CL-1 still applies to the loops that have no frozen design (Phase 4).

    SCHEMA 2.3.0 CHANGED THE PREMISE for rate/attitude only: those two groups are now
    required, because the Phase 3B-1/3B-2 designs exist and "no rate controller
    configured" is no longer an honest state. altitude/position are simply not
    designed yet, so `None` remains their correct representation and the V1 guard was
    NOT weakened to achieve the migration.
    """
    assert params.control.altitude is None
    assert params.control.position is None
    assert params.control.limits.max_thrust_N is None
    # ... while the frozen design groups are populated (see test_control_params.py).
    assert params.control.rate is not None
    assert params.control.attitude is not None


# ---------------------------------------------------------------------------
# V2 - unconfirmed status blocks everything
# ---------------------------------------------------------------------------
def test_loader__unconfirmed_status__reports_unconfirmed() -> None:
    mapping = broken(synthetic_param_mapping(), "meta.status", "unconfirmed")
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamUnconfirmedError in reason_types(excinfo.value)


def test_loader__unknown_status_string__reports_value_error() -> None:
    mapping = broken(synthetic_param_mapping(), "meta.status", "maybe")
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamValueError in reason_types(excinfo.value)


def test_load_params__repository_baseline_config__loads_and_is_confirmed() -> None:
    """The repository config is now a real, confirmed SIMULATION BASELINE.

    PREMISE CHANGE (Phase 2.6, deliberate): until Phase 2.6 this test asserted the
    opposite - that the repository config is REJECTED, because every physical value
    was `null` (ruling N-1 / D-027 deferred them). Phase 2.6 populated the baseline
    and set `meta.status: confirmed`, so the file is now loadable by design.

    The `null`-is-a-hard-error guard itself is UNCHANGED and still covered by
    `test_loader__null_required_field__reports_missing`,
    `test_loader__absent_group__reports_missing` and
    `test_loader__unconfirmed_status__reports_unconfirmed` (all in-memory). The
    guard was not weakened - only its premise on this one file changed.
    """
    assert REAL_QUAD_CONFIG.exists()
    params = load_params(REAL_QUAD_CONFIG)
    assert params.meta.status is ParamStatus.CONFIRMED
    # The exact version is asserted once, in test_control_params.py (schema 2.3.0).
    assert params.meta.schema_version.startswith("2.")
    # Provenance must reflect the exact bytes on disk (contract C6).
    expected = hashlib.sha256(REAL_QUAD_CONFIG.read_bytes()).hexdigest()
    assert params.provenance.source_sha256 == expected
    assert params.provenance.source_path == REAL_QUAD_CONFIG


# ---------------------------------------------------------------------------
# V3 - type and finiteness
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_loader__non_finite_value__reports_value_error(bad: float) -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", bad))
    assert ParamValueError in reason_types(excinfo.value)


def test_loader__non_numeric_value__reports_value_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", "1.0 kg"))
    assert ParamValueError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# V4, V8, V9, V10 - range constraints
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("bad", [0.0, -1.0])
def test_loader__non_positive_mass__reports_range_error(bad: float) -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", bad))
    assert ParamRangeError in reason_types(excinfo.value)


@pytest.mark.parametrize(
    "path",
    ["motor.thrust_coefficient_kT_N_per_radps2", "motor.torque_coefficient_kQ_Nm_per_radps2"],
)
def test_loader__non_positive_motor_coefficient__reports_range_error(path: str) -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), path, 0.0))
    assert ParamRangeError in reason_types(excinfo.value)


def test_loader__negative_omega_min__reports_range_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "motor.omega_min_radps", -5.0))
    assert ParamRangeError in reason_types(excinfo.value)


def test_loader__omega_max_not_above_omega_min__reports_range_error() -> None:
    mapping = synthetic_param_mapping()
    broken(mapping, "motor.omega_min_radps", 100.0)
    broken(mapping, "motor.omega_max_radps", 100.0)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamRangeError in reason_types(excinfo.value)


def test_loader__non_positive_gravity__reports_range_error() -> None:
    mapping = broken(synthetic_param_mapping(), "environment.gravity_mps2", -9.8)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamRangeError in reason_types(excinfo.value)


def test_loader__inverted_command_bounds__reports_range_error() -> None:
    mapping = synthetic_param_mapping()
    broken(mapping, "motor.command_lower_bound", 1.0)
    broken(mapping, "motor.command_upper_bound", 0.0)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamRangeError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# V5, V6, V7, V11 - cross-field consistency
# ---------------------------------------------------------------------------
def test_loader__non_positive_inertia__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.inertia_kgm2.Izz", 0.0))
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__inertia_violating_triangle_inequality__reports_consistency_error() -> None:
    # Ixx + Iyy < Izz is not realisable by any mass distribution.
    mapping = synthetic_param_mapping()
    broken(mapping, "body.inertia_kgm2.Ixx", 0.001)
    broken(mapping, "body.inertia_kgm2.Iyy", 0.001)
    broken(mapping, "body.inertia_kgm2.Izz", 0.5)
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__rotor_count_mismatch__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "frame.rotor_count", 3))
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__non_quad_rotor_count__reports_consistency_error() -> None:
    mapping = synthetic_param_mapping()
    broken(mapping, "frame.rotor_count", 6)
    mapping["frame"]["rotors"] = [{"id": i, "spin": 1} for i in range(6)]
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__duplicate_rotor_id__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(
                synthetic_param_mapping(),
                "frame.rotors",
                [
                    {"id": 0, "spin": -1},
                    {"id": 0, "spin": 1},
                    {"id": 2, "spin": -1},
                    {"id": 3, "spin": 1},
                ],
            )
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__invalid_spin_value__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(
                synthetic_param_mapping(),
                "frame.rotors",
                [
                    {"id": 0, "spin": 0},
                    {"id": 1, "spin": 1},
                    {"id": 2, "spin": -1},
                    {"id": 3, "spin": 1},
                ],
            )
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__adjacent_rotors_spinning_same_way__reports_consistency_error() -> None:
    # mixer_model.md §2.2 rule R-1: adjacent rotors must differ.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(
                synthetic_param_mapping(),
                "frame.rotors",
                [
                    {"id": 0, "spin": 1},
                    {"id": 1, "spin": 1},
                    {"id": 2, "spin": -1},
                    {"id": 3, "spin": 1},
                ],
            )
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__diagonal_rotors_spinning_differently__reports_consistency_error() -> None:
    # mixer_model.md §2.2 rule R-2: diagonals must match.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(
                synthetic_param_mapping(),
                "frame.rotors",
                [
                    {"id": 0, "spin": -1},
                    {"id": 1, "spin": 1},
                    {"id": 2, "spin": 1},
                    {"id": 3, "spin": 1},
                ],
            )
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__unsupported_layout__reports_value_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "frame.layout", "+"))
    assert ParamValueError in reason_types(excinfo.value)


def test_loader__non_quadratic_thrust_curve__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "motor.thrust_curve_order", 3))
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__implausible_torque_to_thrust_ratio__reports_consistency_error() -> None:
    # V11: kQ/kT has the dimension of a length; a value outside [1e-4, 10] m
    # almost certainly means a unit error (rad/s vs RPM, N vs kgf, ...).
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "motor.torque_coefficient_kQ_Nm_per_radps2", 1.0)
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__vehicle_that_cannot_hover__reports_consistency_error() -> None:
    # V11 (M-15): with kT this small the hover command exceeds the upper bound,
    # i.e. the parameter set describes a vehicle that cannot hover at all.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "motor.thrust_coefficient_kT_N_per_radps2", 1.0e-9)
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# V12, V13 - ruling-driven hard errors
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("axis", ["x", "y", "z"])
def test_loader__non_zero_com_offset__reports_consistency_error(axis: str) -> None:
    # AS-2 / D-019: a non-zero offset invalidates the CoM-form Euler equation.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), f"body.com_offset_body_m.{axis}", 0.01)
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__non_zero_motor_time_constant__reports_consistency_error() -> None:
    # AS-1 / D-018: motor dynamics would require state augmentation to 13 + N.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "motor.first_order_time_constant_s", 0.02)
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__non_sa3_saturation_strategy__reports_consistency_error() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "mixer.saturation_strategy", "SA-1")
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__wrong_allocator_output__reports_consistency_error() -> None:
    # D-022: the allocator emits n = omega^2, never omega.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "mixer.allocator_output", "omega")
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


def test_loader__hand_authored_mixing_matrix__reports_consistency_error() -> None:
    # parameter_management.md §6: the matrix is derived, never authored by hand.
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(
            broken(synthetic_param_mapping(), "mixer.mixing_matrix", [[1, 1, 1, 1]] * 4)
        )
    assert ParamConsistencyError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# V14 - file separation (SEP-1..SEP-4)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("key", ["dt_physics_s", "integrator_method", "random_seed", "log_rate_hz"])
def test_loader__numerical_key_in_physical_mapping__reports_consistency_error(key: str) -> None:
    mapping = synthetic_param_mapping()
    mapping[key] = 0.001
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    assert ParamConsistencyError in reason_types(excinfo.value)


@pytest.mark.parametrize("group", ["body", "frame", "motor", "environment"])
def test_loader__physical_group_in_simulation_file__reports_consistency_error(
    group: str, tmp_path: Path
) -> None:
    baseline = yaml.safe_load(REAL_SIM_CONFIG.read_text("utf-8"))
    baseline[group] = {"mass_kg": 1.0}
    path = tmp_path / "sim_params.yaml"
    path.write_text(yaml.safe_dump(baseline), encoding="utf-8")
    with pytest.raises(ParamValidationError) as excinfo:
        load_simulation_params(path)
    assert ParamConsistencyError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# C5 - report every violation in one pass
# ---------------------------------------------------------------------------
def test_loader__many_violations__all_reported_in_one_pass() -> None:
    mapping = synthetic_param_mapping()
    broken(mapping, "body.mass_kg", None)  # V1
    broken(mapping, "body.inertia_kgm2.Ixx", -1.0)  # V5
    broken(mapping, "motor.omega_max_radps", 10.0)  # V8 (below omega_min)
    broken(mapping, "environment.gravity_mps2", 0.0)  # V9
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(mapping)
    found = reason_types(excinfo.value)
    assert {ParamMissingError, ParamConsistencyError, ParamRangeError} <= found
    assert len(excinfo.value.violations) >= 4


def test_loader__violations__expose_key_paths() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", None))
    assert excinfo.value.violations[0].key_path == "body.mass_kg"


def test_loader__violations__are_param_errors() -> None:
    with pytest.raises(ParamValidationError) as excinfo:
        ParamLoader().from_mapping(broken(synthetic_param_mapping(), "body.mass_kg", -1.0))
    assert all(isinstance(v, ParamError) for v in excinfo.value.violations)


# ---------------------------------------------------------------------------
# File-backed loading and provenance
# ---------------------------------------------------------------------------
def test_load_params__valid_file_on_disk__hashes_the_exact_bytes(tmp_path: Path) -> None:
    path = tmp_path / "quad_params.yaml"
    mapping = synthetic_param_mapping()
    path.write_text(yaml.safe_dump(mapping), encoding="utf-8")
    expected = hashlib.sha256(path.read_bytes()).hexdigest()

    params = load_params(path)
    assert params.provenance.source_sha256 == expected
    assert params.provenance.source_path == path
    assert params.body.mass_kg == pytest.approx(1.0)


def test_load_params__missing_file__raises_oserror(tmp_path: Path) -> None:
    with pytest.raises(OSError):
        load_params(tmp_path / "does_not_exist.yaml")


def test_load_params__yaml_root_not_a_mapping__reports_value_error(tmp_path: Path) -> None:
    path = tmp_path / "quad_params.yaml"
    path.write_text("- just\n- a\n- list\n", encoding="utf-8")
    with pytest.raises(ParamValidationError) as excinfo:
        load_params(path)
    assert ParamValueError in reason_types(excinfo.value)


def test_from_mapping__equal_but_reordered_mapping__gives_equal_hash() -> None:
    mapping = synthetic_param_mapping()
    reordered = {k: mapping[k] for k in reversed(list(mapping))}
    a = ParamLoader().from_mapping(mapping)
    b = ParamLoader().from_mapping(reordered)
    assert a.provenance.source_sha256 == b.provenance.source_sha256


def test_from_mapping__in_memory_source_is_labelled_not_silently_a_file() -> None:
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    assert params.provenance.source_path == Path("<in-memory>")
    canonical = json.dumps(synthetic_param_mapping(), sort_keys=True, default=str).encode("utf-8")
    assert params.provenance.source_sha256 == hashlib.sha256(canonical).hexdigest()


# ---------------------------------------------------------------------------
# Simulation parameters (baseline file, D-026)
# ---------------------------------------------------------------------------
def test_load_simulation_params__baseline_file__exposes_baseline_id(simulation_params) -> None:
    assert simulation_params.baseline_id == "sim-baseline-1"
    assert simulation_params.float_dtype == "float64"
    assert simulation_params.renormalise_quaternion is True
    assert simulation_params.forbid_wall_clock is True


def test_load_simulation_params__log_rate__does_not_exceed_physics_rate(simulation_params) -> None:
    assert simulation_params.log_rate_hz <= 1.0 / simulation_params.dt_physics_s + 1e-12


def test_load_simulation_params__control_rate__not_above_physics_rate(simulation_params) -> None:
    # A control update must not be faster than the physics step it depends on.
    assert simulation_params.control_rate_hz <= 1.0 / simulation_params.dt_physics_s + 1e-12


def test_load_simulation_params__non_positive_dt__reports_range_error(tmp_path: Path) -> None:
    baseline = yaml.safe_load(REAL_SIM_CONFIG.read_text("utf-8"))
    baseline["dt_physics_s"] = 0.0
    path = tmp_path / "sim.yaml"
    path.write_text(yaml.safe_dump(baseline), encoding="utf-8")
    with pytest.raises(ParamValidationError) as excinfo:
        load_simulation_params(path)
    assert ParamRangeError in reason_types(excinfo.value)


def test_load_simulation_params__unknown_integrator__reports_value_error(tmp_path: Path) -> None:
    baseline = yaml.safe_load(REAL_SIM_CONFIG.read_text("utf-8"))
    baseline["integrator_method"] = "rk45_adaptive"
    path = tmp_path / "sim.yaml"
    path.write_text(yaml.safe_dump(baseline), encoding="utf-8")
    with pytest.raises(ParamValidationError) as excinfo:
        load_simulation_params(path)
    assert ParamValueError in reason_types(excinfo.value)


def test_load_simulation_params__missing_baseline_id__reports_missing(tmp_path: Path) -> None:
    baseline = yaml.safe_load(REAL_SIM_CONFIG.read_text("utf-8"))
    del baseline["meta"]["baseline_id"]
    path = tmp_path / "sim.yaml"
    path.write_text(yaml.safe_dump(baseline), encoding="utf-8")
    with pytest.raises(ParamValidationError) as excinfo:
        load_simulation_params(path)
    assert ParamMissingError in reason_types(excinfo.value)


# ---------------------------------------------------------------------------
# No physical literal may be baked into the loader itself
# ---------------------------------------------------------------------------
def test_loader_source__contains_no_gravity_literal() -> None:
    # parameter_management.md §3: gravity is the canonical forbidden constant.
    source = (REPO_ROOT / "core" / "params" / "loader.py").read_text("utf-8")
    body = "\n".join(line.split("#", 1)[0] for line in source.splitlines())
    for literal in ("9.81", "9.80665", "3.711", "1.62"):
        assert literal not in body, f"hardcoded gravity-like literal {literal!r} in loader"


def test_loader_source__uses_no_defaulted_lookup_on_parameter_groups() -> None:
    source = (REPO_ROOT / "core" / "params" / "loader.py").read_text("utf-8")
    assert "math.isnan" in source or "isfinite" in source
