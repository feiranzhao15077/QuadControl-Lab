"""Formula audit contract tests use only handmade UPDATE snapshots."""

from __future__ import annotations

import ast
import subprocess
from dataclasses import replace
from math import isfinite
from pathlib import Path
from typing import Any, cast

import numpy as np
import pytest

from core.state.quaternion import quaternion_from_euler_zyx, rotate_world_to_body
from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot
from experiments.simulation import layer_a_controlled_input as frozen_inputs
from experiments.simulation.layer_a_controlled_input import (
    GRAVITY_MPS2,
    LayerAFormulaCheckAudit,
    aggregate_formula_audits,
    audit_update_formula,
    check_update_formula,
)


def _snapshot() -> AttitudeEstimatorDiagnosticSnapshot:
    prediction = quaternion_from_euler_zyx(0.1, 0.0, 0.0)
    measured = np.array([0.0, 0.0, 1.0])
    predicted = rotate_world_to_body(prediction, measured)
    alignment = np.cross(measured, predicted)
    fraction = 0.03
    delta = np.concatenate(([1.0], 0.5 * fraction * alignment))
    delta /= np.linalg.norm(delta)
    return AttitudeEstimatorDiagnosticSnapshot(
        timestamp=0.01,
        sample_index=None,
        event_kind="UPDATE",
        specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY_MPS2]),
        angular_velocity_body_radps=np.array([0.2, 0.0, 0.0]),
        specific_force_norm=GRAVITY_MPS2,
        correction_gate_pass=True,
        gate_reason="APPLIED",
        dt_s=0.01,
        corrected_gyro_body_radps=np.array([0.2, 0.0, 0.0]),
        q_pred_wb=prediction,
        predicted_up_body=predicted,
        measured_specific_force_direction_body=measured,
        alignment_error_body=alignment,
        correction_fraction=fraction,
        delta_q_body=delta,
        q_after_correction_wb=prediction,
    )


def _changed_vector(
    snapshot: AttitudeEstimatorDiagnosticSnapshot, field: str, delta: float
) -> AttitudeEstimatorDiagnosticSnapshot:
    original = getattr(snapshot, field)
    assert original is not None
    changed = np.array(original, copy=True)
    changed[0] += delta
    return cast(
        AttitudeEstimatorDiagnosticSnapshot, cast(Any, replace)(snapshot, **{field: changed})
    )


@pytest.mark.parametrize(
    "field,delta,expected",
    [
        (None, 0.0, True),
        ("measured_specific_force_direction_body", 1e-6, False),
        ("predicted_up_body", 1e-6, False),
        ("alignment_error_body", 1e-6, False),
        ("delta_q_body", 1e-6, False),
        ("measured_specific_force_direction_body", 0.9e-10, True),
        ("measured_specific_force_direction_body", 1.1e-10, False),
    ],
)
def test_structured_and_bool_checker_agree_with_frozen_cases(
    field: str | None, delta: float, expected: bool
) -> None:
    snapshot = _snapshot()
    if field is not None:
        snapshot = _changed_vector(snapshot, field, delta)
    audit = audit_update_formula(snapshot)
    assert audit.passed is expected
    assert check_update_formula(snapshot) is expected
    assert audit.checked_field_count == 5
    assert audit.max_abs_residual is not None
    assert isfinite(audit.max_abs_residual)
    assert (audit.max_abs_residual <= 1e-10) is expected
    assert (audit.failed_field_count == 0) is expected


def test_scalar_fraction_mismatch_and_quaternion_sign_equivalence() -> None:
    snapshot = _snapshot()
    assert snapshot.correction_fraction is not None
    bad = replace(snapshot, correction_fraction=snapshot.correction_fraction + 1e-6)
    audit = audit_update_formula(bad)
    assert not audit.passed and audit.failed_field_count == 1
    assert audit.max_abs_residual is not None and audit.max_abs_residual > 1e-10
    assert not check_update_formula(bad)

    assert snapshot.delta_q_body is not None
    sign_flipped = replace(snapshot, delta_q_body=-snapshot.delta_q_body)
    equivalent = audit_update_formula(sign_flipped)
    assert equivalent.passed and check_update_formula(sign_flipped)
    assert equivalent.max_abs_residual is not None
    assert equivalent.max_abs_residual <= 1e-10


def test_bool_compatibility_against_committed_pre_repair_checker() -> None:
    root = Path(__file__).resolve().parents[2]
    baseline = "13956e7b099513ec0233c881c44398483a34bf31"
    source = subprocess.run(
        ["git", "show", f"{baseline}:experiments/simulation/layer_a_controlled_input.py"],
        cwd=root, check=True, capture_output=True, text=True,
    ).stdout
    definition = next(
        node for node in ast.parse(source).body
        if isinstance(node, ast.FunctionDef) and node.name == "check_update_formula"
    )
    namespace: dict[str, Any] = {
        "AttitudeEstimatorDiagnosticSnapshot": AttitudeEstimatorDiagnosticSnapshot,
        "np": np,
        "rotate_world_to_body": rotate_world_to_body,
        "_UP_WORLD": np.array([0.0, 0.0, 1.0]),
        "GRAVITY_MPS2": frozen_inputs.GRAVITY_MPS2,
        "NORM_TOLERANCE_MPS2": frozen_inputs.NORM_TOLERANCE_MPS2,
        "CORRECTION_GAIN_S": frozen_inputs.CORRECTION_GAIN_S,
    }
    old_code = compile(ast.Module(body=[definition], type_ignores=[]), "frozen-checker", "exec")
    exec(old_code, namespace)
    old_checker = namespace["check_update_formula"]
    original = _snapshot()
    assert original.delta_q_body is not None
    assert original.correction_fraction is not None
    samples = (
        original,
        _changed_vector(original, "measured_specific_force_direction_body", 1e-6),
        _changed_vector(original, "predicted_up_body", 1e-6),
        _changed_vector(original, "alignment_error_body", 1e-6),
        _changed_vector(original, "delta_q_body", 1e-6),
        _changed_vector(original, "measured_specific_force_direction_body", 0.9e-10),
        _changed_vector(original, "measured_specific_force_direction_body", 1.1e-10),
        replace(original, correction_fraction=original.correction_fraction + 1e-6),
        replace(original, delta_q_body=-original.delta_q_body),
    )
    for sample in samples:
        assert old_checker(sample) is audit_update_formula(sample).passed
        assert old_checker(sample) is check_update_formula(sample)


def test_case_aggregation_uses_actual_audits_and_rejects_incomplete_sets() -> None:
    valid = audit_update_formula(_snapshot())
    passed = aggregate_formula_audits((valid,) * 200, update_event_count=200)
    assert passed.to_schema_record() == {
        "checked_update_count": 200,
        "failure_count": 0,
        "max_abs_residual": valid.max_abs_residual,
        "pass": True,
    }
    failed = audit_update_formula(_changed_vector(_snapshot(), "alignment_error_body", 1e-6))
    mixed = aggregate_formula_audits((valid,) * 199 + (failed,), update_event_count=200)
    assert mixed.checked_update_count == 200
    assert mixed.failure_count == 1
    assert not mixed.passed
    assert mixed.max_abs_residual == failed.max_abs_residual
    with pytest.raises(ValueError, match="exactly 200"):
        aggregate_formula_audits((valid,) * 199, update_event_count=200)


@pytest.mark.parametrize("nonfinite", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_checked_field_has_no_forged_residual(nonfinite: float) -> None:
    snapshot = _snapshot()
    corrupted = np.array([nonfinite, 0.0, 1.0])
    object.__setattr__(snapshot, "measured_specific_force_direction_body", corrupted)
    audit = audit_update_formula(snapshot)
    assert not audit.passed
    assert audit.max_abs_residual is None
    assert audit.checked_field_count == 0
    assert not check_update_formula(snapshot)
    with pytest.raises(ValueError, match="invalid audit"):
        aggregate_formula_audits((audit,) * 200, update_event_count=200)


def test_nonfinite_audit_object_is_rejected() -> None:
    with pytest.raises(ValueError, match="computed checker"):
        LayerAFormulaCheckAudit(
            passed=False,
            max_abs_residual=float("inf"),
            checked_field_count=5,
            failed_field_count=1,
        )
