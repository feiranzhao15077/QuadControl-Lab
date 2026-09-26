"""Synthetic execution-boundary tests; no 201-event estimator harness calls."""

from __future__ import annotations

import ast
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from core.state.quaternion import quaternion_from_euler_zyx, rotate_world_to_body
from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.layer_a_controlled_input import (
    LAYER_A1_GRAVITY_CONSISTENT as A1,
)
from experiments.simulation.layer_a_controlled_input import (
    LAYER_A2_BODY_Z_DIRECTION as A2,
)
from experiments.simulation.layer_a_controlled_input import (
    CaseId,
    LayerASample,
    layer_a_sample,
)
from experiments.simulation.layer_a_execution_identity import (
    build_layer_a_execution_descriptor,
    generate_layer_a_experiment_id,
)
from experiments.simulation.layer_a_formal_runner import (
    LayerAFormalPreflight,
    run_formal_layer_a,
)
from experiments.simulation.layer_a_result_assembler import assemble_layer_a_result
from experiments.simulation.layer_a_result_schema import validate_layer_a_result

HEAD = "a" * 40


def _environment() -> EnvironmentFingerprint:
    return EnvironmentFingerprint(
        "3.11.0", "test-platform", (("numpy", "1"), ("PyYAML", "1"), ("scipy", "1")),
    )


def _descriptor() -> Any:
    return build_layer_a_execution_descriptor(
        execution_commit=HEAD, environment_fingerprint=_environment(),
    )


def _snapshot(sample: LayerASample) -> AttitudeEstimatorDiagnosticSnapshot:
    force = sample.measurement.specific_force_body_mps2
    gyro = sample.measurement.angular_velocity_body_radps
    common: dict[str, Any] = {
        "timestamp": sample.measurement.time_s, "sample_index": None,
        "specific_force_body_mps2": force, "angular_velocity_body_radps": gyro,
        "specific_force_norm": float(np.linalg.norm(force)),
        "corrected_gyro_body_radps": gyro,
        "q_after_correction_wb": sample.truth_q_wb,
    }
    if sample.index == 0:
        return AttitudeEstimatorDiagnosticSnapshot(
            event_kind="INITIALIZE", correction_gate_pass=None,
            gate_reason="INITIALIZATION_NORM_ACCEPTED", dt_s=None,
            q_pred_wb=None, predicted_up_body=None,
            measured_specific_force_direction_body=None, alignment_error_body=None,
            correction_fraction=None, delta_q_body=None, **common,
        )
    measured = force / np.linalg.norm(force)
    predicted = rotate_world_to_body(sample.truth_q_wb, np.array([0.0, 0.0, 1.0]))
    alignment = np.cross(measured, predicted)
    delta = np.concatenate(([1.0], 0.015 * alignment))
    delta /= np.linalg.norm(delta)
    return AttitudeEstimatorDiagnosticSnapshot(
        event_kind="UPDATE", correction_gate_pass=True, gate_reason="APPLIED",
        dt_s=0.01, q_pred_wb=sample.truth_q_wb, predicted_up_body=predicted,
        measured_specific_force_direction_body=measured,
        alignment_error_body=alignment, correction_fraction=0.03,
        delta_q_body=delta, **common,
    )


def _output(
    case_id: CaseId,
) -> tuple[tuple[LayerASample, AttitudeEstimatorDiagnosticSnapshot], ...]:
    return tuple((sample := layer_a_sample(case_id, index), _snapshot(sample))
                 for index in range(201))


def test_identity_is_canonical_sensitive_complete_and_immutable() -> None:
    descriptor = _descriptor()
    payload = descriptor.identity_payload()
    assert generate_layer_a_experiment_id(payload) == descriptor.experiment_id
    reversed_payload = dict(reversed(list(payload.items())))
    assert generate_layer_a_experiment_id(reversed_payload) == descriptor.experiment_id
    for field in payload:
        changed = dict(payload)
        value = changed[field]
        if isinstance(value, dict):
            changed[field] = dict(value) | {"python_version": "3.12.0"}
        elif len(value) in (40, 64) and all(char in "0123456789abcdef" for char in value):
            changed[field] = ("b" if value[0] != "b" else "c") + value[1:]
        else:
            changed[field] = value + "-changed"
        assert generate_layer_a_experiment_id(changed) != descriptor.experiment_id
        with pytest.raises(ValueError):
            incomplete = {key: val for key, val in payload.items() if key != field}
            generate_layer_a_experiment_id(incomplete)
    with pytest.raises(FrozenInstanceError):
        descriptor.execution_commit = "b" * 40
    with pytest.raises(ValueError):
        replace(descriptor, experiment_id="phase3-layer-a-wrong")


@pytest.fixture
def outputs() -> tuple[Any, Any]:
    return _output(A1), _output(A2)


def test_synthetic_assembly_is_valid_and_preserves_checker_audit(outputs: tuple[Any, Any]) -> None:
    record = assemble_layer_a_result(_descriptor(), *outputs)
    validate_layer_a_result(record)
    assert record["analysis"]["input_parity"] == dict.fromkeys(
        record["analysis"]["input_parity"], True,
    )
    for case in (A1, A2):
        checker = record["analysis"]["case_results"][case]["formula_checker"]
        assert checker == {
            "checked_update_count": 200, "failure_count": 0,
            "max_abs_residual": pytest.approx(0.0, abs=1e-10), "pass": True,
        }
    assert record["analysis"]["criterion_evaluation"]["final_status"] == "NOT_SUPPORTED"


@pytest.mark.parametrize("fault", ["missing", "duplicate", "time", "kind", "fixture"])
def test_event_binding_rejects_faults(outputs: tuple[Any, Any], fault: str) -> None:
    a1, a2 = outputs
    changed = list(a1)
    if fault == "missing":
        changed.pop(5)
    elif fault == "duplicate":
        changed[5] = changed[4]
    elif fault == "time":
        changed[5] = (changed[5][0], replace(changed[5][1], timestamp=0.07))
    elif fault == "kind":
        changed[5] = (changed[5][0], changed[0][1])
    else:
        changed[5] = (layer_a_sample(A2, 5), changed[5][1])
    with pytest.raises((ValueError, TypeError)):
        assemble_layer_a_result(_descriptor(), tuple(changed), a2)


def test_formula_failure_is_unresolved(outputs: tuple[Any, Any]) -> None:
    a1, a2 = outputs
    changed = list(a2)
    snapshot = changed[1][1]
    assert snapshot.measured_specific_force_direction_body is not None
    measured = np.array(snapshot.measured_specific_force_direction_body)
    measured[0] += 1e-6
    changed[1] = (changed[1][0], replace(snapshot, measured_specific_force_direction_body=measured))
    record = assemble_layer_a_result(_descriptor(), a1, tuple(changed))
    assert record["analysis"]["criterion_evaluation"]["final_status"] == "UNRESOLVED"
    assert record["analysis"]["case_results"][A2]["formula_checker"]["failure_count"] == 1


def test_nonfinite_formula_audit_rejected(outputs: tuple[Any, Any], monkeypatch: Any) -> None:
    from experiments.simulation import layer_a_result_assembler as assembler
    from experiments.simulation.layer_a_controlled_input import LayerAFormulaCheckAudit

    monkeypatch.setattr(
        assembler, "audit_update_formula",
        lambda _snapshot: LayerAFormulaCheckAudit(False, None, 0, 0, "NONFINITE"),
    )
    with pytest.raises(ValueError, match="invalid audit"):
        assemble_layer_a_result(_descriptor(), *outputs)


def test_roll_inapplicability_is_unresolved(outputs: tuple[Any, Any]) -> None:
    a1, a2 = outputs
    changed = list(a2)
    sample, snapshot = changed[1]
    changed[1] = (sample, replace(
        snapshot, q_after_correction_wb=quaternion_from_euler_zyx(0.0, 0.1, 0.0),
    ))
    record = assemble_layer_a_result(_descriptor(), a1, tuple(changed))
    result = record["analysis"]["case_results"][A2]
    assert result["roll_applicability"]["applicable"] is False
    assert result["frozen_outputs"]["roll_correction_increments_rad"] is None
    assert record["analysis"]["criterion_evaluation"]["final_status"] == "UNRESOLVED"


def test_parity_fault_cannot_support(outputs: tuple[Any, Any]) -> None:
    a1, a2 = outputs
    changed = list(a2)
    sample, snapshot = changed[1]
    changed[1] = (replace(sample, index=2), snapshot)
    with pytest.raises(ValueError):
        assemble_layer_a_result(_descriptor(), a1, tuple(changed))


def test_dry_preflight_never_calls_harness_or_writer(
    monkeypatch: Any, tmp_path: Path,
) -> None:
    from experiments.simulation import layer_a_formal_runner as runner

    monkeypatch.setattr(runner, "_source_identity", lambda _root: (HEAD, ""))
    monkeypatch.setattr(runner, "capture_environment_fingerprint", _environment)
    monkeypatch.setattr(runner, "run_layer_a_case", lambda _case: pytest.fail("harness called"))
    gate = run_formal_layer_a(
        expected_head=HEAD, expected_environment_sha256=_environment().sha256,
        output_root=tmp_path,
    )
    assert isinstance(gate, LayerAFormalPreflight)
    assert gate.a1_execution_count == gate.a2_execution_count == 0
    assert not list(tmp_path.iterdir())
    with pytest.raises(ValueError, match="source commit"):
        run_formal_layer_a(
            expected_head="b" * 40, expected_environment_sha256=_environment().sha256,
            output_root=tmp_path,
        )
    monkeypatch.setattr(runner, "_source_identity", lambda _root: (HEAD, " M source.py"))
    with pytest.raises(ValueError, match="clean source commit"):
        run_formal_layer_a(
            expected_head=HEAD, expected_environment_sha256=_environment().sha256,
            output_root=tmp_path,
        )
    monkeypatch.setattr(runner, "_source_identity", lambda _root: (HEAD, ""))
    with pytest.raises(ValueError, match="environment"):
        run_formal_layer_a(
            expected_head=HEAD, expected_environment_sha256="0" * 64, output_root=tmp_path,
        )
    with pytest.raises(ValueError, match="experiment identity"):
        run_formal_layer_a(
            expected_head=HEAD, expected_environment_sha256=_environment().sha256,
            output_root=tmp_path, expected_experiment_id="wrong",
        )
    gate.destination.mkdir()
    with pytest.raises(FileExistsError):
        run_formal_layer_a(
            expected_head=HEAD, expected_environment_sha256=_environment().sha256,
            output_root=tmp_path,
        )


def test_writer_only_after_completed_validation(
    outputs: tuple[Any, Any], monkeypatch: Any, tmp_path: Path,
) -> None:
    from experiments.simulation import layer_a_formal_runner as runner

    monkeypatch.setattr(runner, "_source_identity", lambda _root: (HEAD, ""))
    monkeypatch.setattr(runner, "capture_environment_fingerprint", _environment)
    monkeypatch.setattr(
        runner, "run_layer_a_case", lambda case: outputs[0] if case == A1 else outputs[1],
    )
    publishes: list[dict[str, Any]] = []
    def publish(_self: Any, record: dict[str, Any]) -> Path:
        publishes.append(record)
        return tmp_path / "published"

    monkeypatch.setattr(runner.LayerAResultWriter, "publish", publish)
    monkeypatch.setattr(
        runner, "assemble_layer_a_result", lambda *_args: (_ for _ in ()).throw(ValueError("bad")),
    )
    with pytest.raises(ValueError, match="bad"):
        run_formal_layer_a(
            expected_head=HEAD, expected_environment_sha256=_environment().sha256,
            output_root=tmp_path, dry_run=False,
        )
    assert publishes == []


def test_assembler_pure_import_and_single_checker_source() -> None:
    from experiments.simulation import layer_a_result_assembler as assembler
    from experiments.simulation import layer_a_result_writer as writer

    source = Path(assembler.__file__).read_text(encoding="utf-8")
    tree = ast.parse(source)
    imports = [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)]
    assert not any(name and any(part in name for part in (
        "controller", "plant", "scheduler",
    )) for name in imports)
    assert "audit_update_formula" in source and "aggregate_formula_audits" in source
    assert "np.cross(" not in source and "max_abs_residual" not in source
    assert "open(" not in source and "write_text(" not in source
    writer_source = Path(writer.__file__).read_text(encoding="utf-8")
    assert "run_layer_a_case" not in writer_source
    assert "MinimalAttitudeEstimator" not in writer_source
