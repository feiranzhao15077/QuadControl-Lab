"""Synthetic schema/writer fixtures only; never execute the Layer A harness."""

from __future__ import annotations

import ast
import copy
from collections.abc import Callable
from dataclasses import asdict
from pathlib import Path
from typing import Any, cast

import pytest

from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.layer_a_controlled_input import CaseId, LayerADescriptor
from experiments.simulation.layer_a_result_schema import (
    A1,
    A2,
    CASE_IDS,
    CRITERION_IDENTITY,
    DESCRIPTOR_HASHES,
    HARNESS_COMMIT,
    INSTRUMENTATION_COMMIT,
    INSTRUMENTATION_SOURCE_SHA256,
    PARENT_PROTOCOL_IDENTITY,
    SCHEMA_VERSION,
    LayerAResultSchemaError,
    canonical_json_bytes,
    validate_layer_a_result,
)
from experiments.simulation.layer_a_result_writer import (
    LayerAResultWriter,
    validate_published_layer_a,
)


def _event(index: int) -> dict[str, object]:
    timestamp = 0.01 * index
    kind = "INITIALIZE" if index == 0 else "UPDATE"
    force = [0.0, 0.0, 9.80665]
    gyro = [0.2, 0.0, 0.0]
    snapshot = {
        "timestamp": timestamp,
        "sample_index": None,
        "event_kind": kind,
        "specific_force_body_mps2": force,
        "angular_velocity_body_radps": gyro,
        "specific_force_norm": 9.80665,
        "correction_gate_pass": None if index == 0 else True,
        "gate_reason": "INITIALIZATION_NORM_ACCEPTED" if index == 0 else "APPLIED",
        "dt_s": None if index == 0 else 0.01,
        "corrected_gyro_body_radps": gyro,
        "q_pred_wb": None if index == 0 else [1.0, 0.0, 0.0, 0.0],
        "predicted_up_body": None if index == 0 else [0.0, 0.0, 1.0],
        "measured_specific_force_direction_body": None if index == 0 else [0.0, 0.0, 1.0],
        "alignment_error_body": None if index == 0 else [0.0, 0.0, 0.0],
        "correction_fraction": None if index == 0 else 0.03,
        "delta_q_body": None if index == 0 else [1.0, 0.0, 0.0, 0.0],
        "q_after_correction_wb": [1.0, 0.0, 0.0, 0.0],
    }
    return {
        "fixture_index": index,
        "timestamp": timestamp,
        "event_kind": kind,
        "estimator_sample_index": None,
        "committed_state_step_index": None,
        "held_input_step_index": None,
        "specific_force_body_mps2": force,
        "angular_velocity_body_radps": gyro,
        "truth_q_wb": [1.0, 0.0, 0.0, 0.0],
        "snapshot": snapshot,
    }


def synthetic_result() -> dict[str, Any]:
    """Artificial structure; q/gyro are intentionally not mechanism run output."""
    fingerprint = EnvironmentFingerprint(
        python_version="3.11.9",
        platform="synthetic-test-platform",
        dependencies=(("numpy", "2.4.6"), ("PyYAML", "6.0.3"), ("scipy", "1.17.1")),
    )
    environment = asdict(fingerprint) | {"sha256": fingerprint.sha256}
    environment["dependencies"] = [list(item) for item in fingerprint.dependencies]
    config = {
        "gravity_mps2": 9.80665,
        "gravity_tolerance_mps2": 0.5,
        "gravity_correction_gain_s": 3.0,
    }
    descriptors = {
        case_id: {
            "descriptor": asdict(LayerADescriptor(cast(CaseId, case_id))),
            "descriptor_hash": DESCRIPTOR_HASHES[case_id],
        }
        for case_id in CASE_IDS
    }
    cases = {
        case_id: {
            "case_id": case_id,
            **copy.deepcopy(descriptors[case_id]),
            "event_count": 201,
            "initialize_count": 1,
            "update_count": 200,
            "first_timestamp": 0.0,
            "last_timestamp": 2.0,
            "estimator_configuration": copy.deepcopy(config),
            "event_records": [_event(index) for index in range(201)],
        }
        for case_id in CASE_IDS
    }
    case_results = {
        case_id: {
            "formula_checker": {
                "checked_update_count": 200,
                "failure_count": 0,
                "max_abs_residual": 0.0,
                "pass": True,
            },
            "roll_applicability": {"applicable": True, "reason": None},
            "frozen_outputs": {
                "terminal_attitude_error_rad": 0.0,
                "terminal_roll_error_rad": 0.0,
                "signed_cumulative_correction_roll_rad": 0.0,
                "absolute_correction_variation_total_rad": 0.0,
                "correction_direction_consistency": True,
                "gate_pass_count": 200,
                "roll_correction_increments_rad": [0.0] * 200,
            },
        }
        for case_id in CASE_IDS
    }
    parity = {
        "timestamps_identical": True,
        "gyro_identical": True,
        "specific_force_norms_identical": True,
        "t0_measurement_identical": True,
        "estimator_parameters_identical": True,
        "event_counts_identical": True,
        "initialization_lifecycle_identical": True,
    }
    return {
        "schema_version": SCHEMA_VERSION,
        "experiment_type": "LAYER_A_CONTROLLED_INPUT",
        "experiment_id": "synthetic-layer-a-schema-only",
        "created_by_commit": "a" * 40,
        "harness_commit": HARNESS_COMMIT,
        "instrumentation_commit": INSTRUMENTATION_COMMIT,
        "instrumentation_source_sha256": INSTRUMENTATION_SOURCE_SHA256,
        "environment_fingerprint": environment,
        "estimator_configuration": config,
        "criterion_identity": CRITERION_IDENTITY,
        "parent_protocol_identity": PARENT_PROTOCOL_IDENTITY,
        "descriptors": descriptors,
        "cases": cases,
        "analysis": {
            "input_parity": parity,
            "case_results": case_results,
            "criterion_evaluation": {
                "input_parity_pass": True,
                "formula_consistency_pass": True,
                "sustained_negative_correction_pass": False,
                "terminal_error_gap_pass": False,
                "final_status": "UNRESOLVED",
            },
        },
    }


def _synthetic_support_shape() -> dict[str, Any]:
    """Only exercise schema predicates; this is not an estimator observation."""
    record = synthetic_result()
    outputs = record["analysis"]["case_results"][A2]["frozen_outputs"]
    outputs["terminal_attitude_error_rad"] = 0.02
    outputs["terminal_roll_error_rad"] = -0.02
    outputs["signed_cumulative_correction_roll_rad"] = -0.02
    outputs["absolute_correction_variation_total_rad"] = 0.02
    outputs["roll_correction_increments_rad"] = [-0.0001] * 200
    criteria = record["analysis"]["criterion_evaluation"]
    criteria["sustained_negative_correction_pass"] = True
    criteria["terminal_error_gap_pass"] = True
    criteria["final_status"] = "SUPPORTED"
    return record


def test_synthetic_schema_and_canonical_serialization() -> None:
    record = synthetic_result()
    assert validate_layer_a_result(record) is record
    assert canonical_json_bytes(record) == canonical_json_bytes(copy.deepcopy(record))
    assert canonical_json_bytes(record).endswith(b"\n")
    assert validate_layer_a_result(_synthetic_support_shape())


@pytest.mark.parametrize(
    "change,match",
    [
        (lambda r: r.update(schema_version="wrong"), "schema version"),
        (lambda r: r.update(harness_commit=""), "commit identity"),
        (lambda r: r.update(instrumentation_commit=""), "commit identity"),
        (lambda r: r["descriptors"][A1].update(descriptor_hash="0" * 64), "descriptor hash"),
        (lambda r: r["cases"][A1].update(case_id=A2), "case id"),
        (lambda r: r["cases"][A1].update(event_count=200), "event_count"),
        (lambda r: r["cases"][A1].update(initialize_count=0), "initialize_count"),
        (lambda r: r["cases"][A1].update(update_count=199), "update_count"),
        (lambda r: r["cases"][A1]["event_records"][5].update(fixture_index=6), "fixture_index"),
        (lambda r: r["cases"][A1]["event_records"][6].update(fixture_index=5), "fixture_index"),
        (lambda r: r["cases"][A1]["event_records"][2].update(timestamp=0.03), "timestamp"),
        (
            lambda r: r["cases"][A1]["event_records"][1].update(estimator_sample_index=1),
            "sample index",
        ),
        (
            lambda r: r["cases"][A1]["event_records"][1]["snapshot"].update(q_pred_wb=[1.0, 0.0]),
            "shape",
        ),
        (lambda r: r["cases"][A1]["event_records"][1]["snapshot"].pop("delta_q_body"), "snapshot"),
        (
            lambda r: r["analysis"]["case_results"][A2]["formula_checker"].update(failure_count=1),
            "summary",
        ),
        (lambda r: r["analysis"]["input_parity"].update(gyro_identical=False), "parity audit"),
        (
            lambda r: r["analysis"]["case_results"][A2]["roll_applicability"].update(
                applicable=False, reason="pitch"
            ),
            "roll budget",
        ),
    ],
)
def test_rejects_invalid_completed_record(
    change: Callable[[dict[str, Any]], Any], match: str
) -> None:
    record = synthetic_result()
    change(record)
    with pytest.raises(LayerAResultSchemaError, match=match):
        validate_layer_a_result(record)


@pytest.mark.parametrize("failure", ["formula", "parity", "roll"])
def test_supported_cannot_contradict_audit(failure: str) -> None:
    record = _synthetic_support_shape()
    if failure == "formula":
        record["analysis"]["case_results"][A2]["formula_checker"].update(
            failure_count=1, **{"pass": False}
        )
        record["analysis"]["criterion_evaluation"]["formula_consistency_pass"] = False
    elif failure == "parity":
        event = record["cases"][A2]["event_records"][1]
        event["angular_velocity_body_radps"] = [0.3, 0.0, 0.0]
        event["snapshot"]["angular_velocity_body_radps"] = [0.3, 0.0, 0.0]
        record["analysis"]["input_parity"]["gyro_identical"] = False
        record["analysis"]["criterion_evaluation"]["input_parity_pass"] = False
    else:
        outputs = record["analysis"]["case_results"][A2]["frozen_outputs"]
        for key in (
            "terminal_roll_error_rad",
            "signed_cumulative_correction_roll_rad",
            "absolute_correction_variation_total_rad",
            "correction_direction_consistency",
            "roll_correction_increments_rad",
        ):
            outputs[key] = None
        record["analysis"]["case_results"][A2]["roll_applicability"] = {
            "applicable": False,
            "reason": "ROLL_BUDGET_NOT_APPLICABLE",
        }
        record["analysis"]["criterion_evaluation"]["sustained_negative_correction_pass"] = False
    with pytest.raises(LayerAResultSchemaError, match="SUPPORTED"):
        validate_layer_a_result(record)


def test_atomic_publish_hash_roundtrip_no_overwrite_and_tamper(tmp_path: Path) -> None:
    record = synthetic_result()
    original_bytes = canonical_json_bytes(record)
    writer = LayerAResultWriter(tmp_path)
    destination = writer.publish(record)
    assert canonical_json_bytes(record) == original_bytes
    assert {path.name for path in destination.iterdir()} == {
        "manifest.json",
        f"{A1}.json",
        f"{A2}.json",
        "analysis.json",
    }
    assert canonical_json_bytes(validate_published_layer_a(destination)) == canonical_json_bytes(
        record
    )
    with pytest.raises(FileExistsError):
        writer.publish(record)
    case_file = destination / f"{A1}.json"
    case_file.write_bytes(case_file.read_bytes() + b" ")
    with pytest.raises(LayerAResultSchemaError, match="hash or canonical"):
        validate_published_layer_a(destination)


def test_repeated_synthetic_serialization_has_identical_artifact_bytes(tmp_path: Path) -> None:
    first = LayerAResultWriter(tmp_path / "first").publish(synthetic_result())
    second = LayerAResultWriter(tmp_path / "second").publish(synthetic_result())
    for name in ("manifest.json", f"{A1}.json", f"{A2}.json", "analysis.json"):
        assert (first / name).read_bytes() == (second / name).read_bytes()


def test_publish_failure_cleans_temporary_dir(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    original = LayerAResultWriter._write

    def fail_manifest(path: Path, payload: bytes) -> None:
        if path.name == "manifest.json":
            raise OSError("synthetic writer failure")
        original(path, payload)

    monkeypatch.setattr(LayerAResultWriter, "_write", staticmethod(fail_manifest))
    with pytest.raises(OSError, match="synthetic writer failure"):
        LayerAResultWriter(tmp_path).publish(synthetic_result())
    assert list(tmp_path.iterdir()) == []


def test_writer_import_boundary_and_source_root_rejection() -> None:
    writer_path = (
        Path(__file__).resolve().parents[2] / "experiments/simulation/layer_a_result_writer.py"
    )
    syntax = ast.parse(writer_path.read_text(encoding="utf-8"))
    imports = [node.module for node in ast.walk(syntax) if isinstance(node, ast.ImportFrom)]
    assert not any(
        module.startswith(("estimation", "simulation", "controllers"))
        for module in imports
        if module
    )
    with pytest.raises(ValueError, match="outside"):
        LayerAResultWriter(writer_path.parents[2] / "results")
