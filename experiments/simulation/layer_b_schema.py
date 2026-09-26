"""Independent, validation-only Layer B result contract."""

from __future__ import annotations

from math import isfinite
from typing import Any

from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.estimator_diagnostic_schema import DIAGNOSTIC_SCHEMA_VERSION
from experiments.simulation.layer_b_analysis import final_status
from experiments.simulation.layer_b_diagnostic import validate_event_dt_semantics
from experiments.simulation.layer_b_equivalence import ROW_FIELDS
from experiments.simulation.layer_b_identity import (
    CRITERION_IDENTITY,
    INSTRUMENTATION_COMMIT,
    PARENT_CONFIG_HASH,
    PARENT_ENVIRONMENT,
    PARENT_EXPERIMENT_ID,
    PARENT_HASHES,
    PARENT_PROTOCOL_COMMIT,
    PROTOCOL_COMMIT,
    SCHEMA_VERSION,
    build_descriptor,
)

TOP_FIELDS = frozenset({
    "schema_version", "experiment_id", "execution_commit", "protocol_commit",
    "instrumentation_commit", "diagnostic_schema_version", "parent_experiment_id",
    "parent_protocol_commit", "parent_config_hash", "parent_environment_fingerprint",
    "parent_manifest_sha256", "parent_ideal_sha256", "parent_estimated_sha256",
    "environment_fingerprint", "criterion_identity", "replay_equivalence",
    "replay_shared_record", "diagnostic_events", "formula_audit", "event_integrity",
    "B1_result", "B2_result", "B3_result", "final_status",
})
EVENT_FIELDS = frozenset({
    "timestamp", "sample_index", "event_kind", "committed_state_step_index",
    "held_input_step_index", "specific_force_body_mps2", "specific_force_norm",
    "angular_velocity_body_radps", "dt_s", "corrected_gyro_body_radps", "q_pred_wb",
    "predicted_up_body", "measured_specific_force_direction_body", "correction_gate_pass",
    "gate_reason", "alignment_error_body", "correction_fraction", "delta_q_body",
    "q_after_correction_wb", "truth_q_wb", "truth_acceleration_world_mps2",
})


def _finite_tree(value: Any) -> None:
    if isinstance(value, dict):
        for item in value.values():
            _finite_tree(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            _finite_tree(item)
    elif isinstance(value, float):
        if not isfinite(value):
            raise ValueError("Layer B record contains nonfinite data")
    elif not (isinstance(value, (str, int, bool)) or value is None):
        raise ValueError("Layer B record contains unsupported data")


def validate_layer_b_result(record: dict[str, Any]) -> dict[str, Any]:
    """Reject incomplete identities, events, replay projections and status conflicts."""
    if type(record) is not dict or set(record) != TOP_FIELDS:
        raise ValueError("Layer B top-level schema fields differ")
    if (
        record["schema_version"] != SCHEMA_VERSION
        or record["protocol_commit"] != PROTOCOL_COMMIT
        or record["instrumentation_commit"] != INSTRUMENTATION_COMMIT
        or record["diagnostic_schema_version"] != DIAGNOSTIC_SCHEMA_VERSION
        or record["parent_experiment_id"] != PARENT_EXPERIMENT_ID
        or record["parent_protocol_commit"] != PARENT_PROTOCOL_COMMIT
        or record["parent_config_hash"] != PARENT_CONFIG_HASH
        or record["parent_manifest_sha256"] != PARENT_HASHES["manifest.json"]
        or record["parent_ideal_sha256"] != PARENT_HASHES["IDEAL_BENCHMARK.json"]
        or record["parent_estimated_sha256"] != PARENT_HASHES["ESTIMATED_ATTITUDE_LOOP.json"]
        or record["parent_environment_fingerprint"] != PARENT_ENVIRONMENT
        or record["criterion_identity"] != CRITERION_IDENTITY
    ):
        raise ValueError("Layer B frozen identity differs")
    if type(record["execution_commit"]) is not str or len(record["execution_commit"]) != 40:
        raise ValueError("execution commit missing")
    if type(record["experiment_id"]) is not str or not record["experiment_id"].startswith(
        "phase3-layer-b-"
    ):
        raise ValueError("Layer B experiment ID missing")
    environment = record["environment_fingerprint"]
    try:
        fingerprint = EnvironmentFingerprint(
            python_version=environment["python_version"],
            platform=environment["platform"],
            dependencies=tuple(tuple(item) for item in environment["dependencies"]),
        )
        expected_id = build_descriptor(
            execution_commit=record["execution_commit"], environment_fingerprint=fingerprint,
        ).experiment_id
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("Layer B environment/identity incomplete") from error
    if environment.get("sha256") != fingerprint.sha256 or record["experiment_id"] != expected_id:
        raise ValueError("Layer B experiment identity does not match canonical payload")
    equivalence = record["replay_equivalence"]
    if type(equivalence) is not dict or not {
        "checked_row_count", "checked_field_count", "mismatch_count",
        "first_mismatch_location", "per_field_mismatch", "passed",
    } <= set(equivalence):
        raise ValueError("replay equivalence audit incomplete")
    if equivalence["passed"] != (equivalence["mismatch_count"] == 0):
        raise ValueError("replay equivalence pass contradicts mismatches")
    if type(record["event_integrity"]) is not bool:
        raise ValueError("event integrity flag must be Boolean")
    shared = record["replay_shared_record"]
    if type(shared) is not dict or not {"metadata", "experiment", "initialization", "audit",
                                             "trajectory"} <= set(shared):
        raise ValueError("replay shared record incomplete")
    rows = shared["trajectory"]
    if type(rows) is not list or (equivalence["passed"] and len(rows) != 10000):
        raise ValueError("full replay trajectory missing")
    if any(type(row) is not dict or set(row) != ROW_FIELDS for row in rows):
        raise ValueError("replay row differs from parent 20-field contract")
    events = record["diagnostic_events"]
    if type(events) is not list or len(events) > 1000:
        raise ValueError("diagnostic event inventory invalid")
    for ordinal, event in enumerate(events):
        if type(event) is not dict or set(event) != EVENT_FIELDS:
            raise ValueError("diagnostic event fields incomplete")
        if (
            event["sample_index"] != 10 * ordinal
            or event["committed_state_step_index"] != 10 * ordinal
            or event["held_input_step_index"] != 10 * ordinal - 1
            or event["timestamp"] != 0.01 * ordinal
            or event["event_kind"] != ("INITIALIZE" if ordinal == 0 else "UPDATE")
        ):
            raise ValueError("diagnostic event provenance mismatch")
        validate_event_dt_semantics(
            timestamp=event["timestamp"],
            previous_timestamp=events[ordinal - 1]["timestamp"] if ordinal else None,
            dt_s=event["dt_s"],
        )
    if record["event_integrity"] is True and len(events) != 1000:
        raise ValueError("complete event audit requires 1000 events")
    for key in ("B1_result", "B2_result", "B3_result", "formula_audit"):
        if type(record[key]) is not dict or record[key].get("status") not in (
            "PASS", "FAIL", "UNRESOLVED",
        ):
            raise ValueError(f"{key} missing status")
    status = record["final_status"]
    if status not in ("SUPPORTED", "NOT_SUPPORTED", "UNRESOLVED"):
        raise ValueError("invalid Layer B final status")
    expected_status = final_status(
        equivalence=equivalence["passed"], event_integrity=record["event_integrity"],
        formula=record["formula_audit"], b1=record["B1_result"],
        b2=record["B2_result"], b3=record["B3_result"],
    )
    if status != expected_status:
        raise ValueError("Layer B final status differs from frozen evaluator")
    if status == "SUPPORTED" and (
        not equivalence["passed"] or record["event_integrity"] is not True
        or any(record[key]["status"] != "PASS" for key in (
            "formula_audit", "B1_result", "B2_result", "B3_result",
        ))
    ):
        raise ValueError("SUPPORTED conflicts with mechanism gates")
    _finite_tree(record)
    return record
