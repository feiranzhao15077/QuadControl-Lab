"""Versioned, validation-only schema for a completed Layer A mechanism record.

This module never runs the estimator, synthesizes measurements, or computes a
mechanism result. Frozen descriptor digests bind it to the 3.7.7a harness.
"""

from __future__ import annotations

import hashlib
import json
import re
from itertools import accumulate
from math import isfinite, sqrt
from typing import Any

SCHEMA_VERSION = "phase3.7.7.layer_a.v1"
EXPERIMENT_TYPE = "LAYER_A_CONTROLLED_INPUT"
CRITERION_IDENTITY = "phase3.7.7a.layer_a.criteria.v1"
HARNESS_COMMIT = "43a2499b31a578d03ee879b3266808f2d0c758f4"
INSTRUMENTATION_COMMIT = "64bb6f1bd7dd0103bc03a1317dbd8d4a286bd8b1"
INSTRUMENTATION_SOURCE_SHA256 = "23e8820822e9d27c12150dc6efb52287406b866ce901da0cdf5d8d52b87544c9"
PARENT_PROTOCOL_IDENTITY = "cf13a880b1a94fefc6483f9084baf0cda9e85301"
A1 = "LAYER_A1_GRAVITY_CONSISTENT"
A2 = "LAYER_A2_BODY_Z_DIRECTION"
CASE_IDS = (A1, A2)
DESCRIPTOR_HASHES = {
    A1: "ede3cf13ee879969885e74d78b8e0584cee80225c12be1e48de06b6a5fc6a5f2",
    A2: "8181c1ba2b41280493812ed654e9b078128d9fdfda4089b33a34a01b48ce8c15",
}
CASE_FILES = {case: f"{case}.json" for case in CASE_IDS}
ARTIFACT_FILES = (CASE_FILES[A1], CASE_FILES[A2], "analysis.json")
_ID_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*\Z")
_TOP_KEYS = {
    "schema_version",
    "experiment_type",
    "experiment_id",
    "created_by_commit",
    "harness_commit",
    "instrumentation_commit",
    "instrumentation_source_sha256",
    "environment_fingerprint",
    "estimator_configuration",
    "criterion_identity",
    "parent_protocol_identity",
    "descriptors",
    "cases",
    "analysis",
}
_SNAPSHOT_KEYS = {
    "timestamp",
    "sample_index",
    "event_kind",
    "specific_force_body_mps2",
    "angular_velocity_body_radps",
    "specific_force_norm",
    "correction_gate_pass",
    "gate_reason",
    "dt_s",
    "corrected_gyro_body_radps",
    "q_pred_wb",
    "predicted_up_body",
    "measured_specific_force_direction_body",
    "alignment_error_body",
    "correction_fraction",
    "delta_q_body",
    "q_after_correction_wb",
}
_EVENT_KEYS = {
    "fixture_index",
    "timestamp",
    "event_kind",
    "estimator_sample_index",
    "committed_state_step_index",
    "held_input_step_index",
    "specific_force_body_mps2",
    "angular_velocity_body_radps",
    "truth_q_wb",
    "snapshot",
}
_PARITY_KEYS = {
    "timestamps_identical",
    "gyro_identical",
    "specific_force_norms_identical",
    "t0_measurement_identical",
    "estimator_parameters_identical",
    "event_counts_identical",
    "initialization_lifecycle_identical",
}


class LayerAResultSchemaError(ValueError):
    """A completed Layer A record violates its frozen result contract."""


def canonical_json_bytes(value: Any) -> bytes:
    """UTF-8, sorted keys, compact separators, Python finite float repr, final LF."""
    try:
        return (
            json.dumps(
                value, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False
            )
            + "\n"
        ).encode("utf-8")
    except (TypeError, ValueError) as error:
        raise LayerAResultSchemaError("record is not finite JSON data") from error


def _digest(value: Any) -> str:
    return hashlib.sha256(canonical_json_bytes(value).removesuffix(b"\n")).hexdigest()


def _record(value: Any, keys: set[str], name: str) -> dict[str, Any]:
    if type(value) is not dict or set(value) != keys:
        raise LayerAResultSchemaError(f"{name} fields are incomplete or unexpected")
    return value


def _finite(value: Any, name: str, *, nonnegative: bool = False) -> float:
    if type(value) not in (int, float) or not isfinite(value):
        raise LayerAResultSchemaError(f"{name} must be finite")
    if nonnegative and value < 0:
        raise LayerAResultSchemaError(f"{name} must be nonnegative")
    return float(value)


def _integer(value: Any, expected: int | None, name: str) -> None:
    if type(value) is not int or value < 0 or (expected is not None and value != expected):
        raise LayerAResultSchemaError(f"{name} has wrong index or count")


def _vector(value: Any, size: int, name: str, *, unit: bool = False) -> None:
    if type(value) is not list or len(value) != size:
        raise LayerAResultSchemaError(f"{name} has wrong shape")
    entries = [_finite(item, name) for item in value]
    if unit and abs(sum(item * item for item in entries) ** 0.5 - 1.0) > 1e-9:
        raise LayerAResultSchemaError(f"{name} must be a unit quaternion")


def _hex(value: Any, length: int, name: str) -> None:
    if (
        type(value) is not str
        or len(value) != length
        or any(c not in "0123456789abcdef" for c in value)
    ):
        raise LayerAResultSchemaError(f"{name} must be lowercase hex")


def _snapshot(snapshot: Any, event: dict[str, Any], index: int) -> None:
    item = _record(snapshot, _SNAPSHOT_KEYS, "snapshot")
    if (
        item["sample_index"] is not None
        or item["timestamp"] != event["timestamp"]
        or item["event_kind"] != event["event_kind"]
        or item["specific_force_body_mps2"] != event["specific_force_body_mps2"]
        or item["angular_velocity_body_radps"] != event["angular_velocity_body_radps"]
    ):
        raise LayerAResultSchemaError("snapshot provenance differs from fixture event")
    _finite(item["specific_force_norm"], "specific_force_norm", nonnegative=True)
    force_norm = sqrt(sum(value * value for value in event["specific_force_body_mps2"]))
    if abs(item["specific_force_norm"] - force_norm) > 1e-10:
        raise LayerAResultSchemaError("snapshot specific-force norm differs from input")
    for name in (
        "specific_force_body_mps2",
        "angular_velocity_body_radps",
        "corrected_gyro_body_radps",
    ):
        _vector(item[name], 3, name)
    _vector(item["q_after_correction_wb"], 4, "q_after_correction_wb", unit=True)
    if index == 0:
        if (
            item["correction_gate_pass"] is not None
            or item["gate_reason"] != "INITIALIZATION_NORM_ACCEPTED"
        ):
            raise LayerAResultSchemaError("initialization has no correction gate")
        if any(
            item[name] is not None
            for name in (
                "dt_s",
                "q_pred_wb",
                "predicted_up_body",
                "measured_specific_force_direction_body",
                "alignment_error_body",
                "correction_fraction",
                "delta_q_body",
            )
        ):
            raise LayerAResultSchemaError("initialization contains unexecuted correction fields")
        return
    dt_s = _finite(item["dt_s"], "dt_s")
    if dt_s <= 0 or abs(dt_s - 0.01) > 1e-12:
        raise LayerAResultSchemaError("UPDATE dt differs from frozen fixture")
    _vector(item["q_pred_wb"], 4, "q_pred_wb", unit=True)
    _vector(item["delta_q_body"], 4, "delta_q_body", unit=True)
    if item["correction_gate_pass"] is True:
        if item["gate_reason"] != "APPLIED":
            raise LayerAResultSchemaError("applied gate reason mismatch")
        for name in (
            "predicted_up_body",
            "measured_specific_force_direction_body",
            "alignment_error_body",
        ):
            _vector(item[name], 3, name)
        fraction = _finite(item["correction_fraction"], "correction_fraction")
        if not 0 <= fraction <= 1:
            raise LayerAResultSchemaError("correction fraction outside [0,1]")
    elif item["correction_gate_pass"] is False:
        if (
            item["gate_reason"] != "SKIPPED_NORM_GATE"
            or any(
                item[name] is not None
                for name in (
                    "predicted_up_body",
                    "measured_specific_force_direction_body",
                    "alignment_error_body",
                    "correction_fraction",
                )
            )
            or item["delta_q_body"] != [1.0, 0.0, 0.0, 0.0]
        ):
            raise LayerAResultSchemaError("skipped gate contains unexecuted correction")
    else:
        raise LayerAResultSchemaError("UPDATE gate result is missing")


def validate_case(case: Any, case_id: str) -> dict[str, Any]:
    item = _record(
        case,
        {
            "case_id",
            "descriptor",
            "descriptor_hash",
            "event_count",
            "initialize_count",
            "update_count",
            "first_timestamp",
            "last_timestamp",
            "estimator_configuration",
            "event_records",
        },
        "case",
    )
    if item["case_id"] != case_id or case_id not in CASE_IDS:
        raise LayerAResultSchemaError("wrong A1/A2 case id")
    if (
        item["descriptor_hash"] != DESCRIPTOR_HASHES[case_id]
        or _digest(item["descriptor"]) != item["descriptor_hash"]
    ):
        raise LayerAResultSchemaError("case descriptor hash mismatch")
    _validate_config(item["estimator_configuration"])
    for name, expected in (("event_count", 201), ("initialize_count", 1), ("update_count", 200)):
        _integer(item[name], expected, name)
    if item["first_timestamp"] != 0.0 or item["last_timestamp"] != 2.0:
        raise LayerAResultSchemaError("case time endpoints mismatch")
    events = item["event_records"]
    if type(events) is not list or len(events) != 201:
        raise LayerAResultSchemaError("case requires 201 event records")
    for index, raw in enumerate(events):
        event = _record(raw, _EVENT_KEYS, "event")
        _integer(event["fixture_index"], index, "fixture_index")
        expected_kind = "INITIALIZE" if index == 0 else "UPDATE"
        if event["timestamp"] != 0.01 * index or event["event_kind"] != expected_kind:
            raise LayerAResultSchemaError("event timestamp, order, or kind mismatch")
        if any(
            event[name] is not None
            for name in (
                "estimator_sample_index",
                "committed_state_step_index",
                "held_input_step_index",
            )
        ):
            raise LayerAResultSchemaError("Layer A has no plant step or estimator sample index")
        _vector(event["specific_force_body_mps2"], 3, "specific_force_body_mps2")
        _vector(event["angular_velocity_body_radps"], 3, "angular_velocity_body_radps")
        _vector(event["truth_q_wb"], 4, "truth_q_wb", unit=True)
        _snapshot(event["snapshot"], event, index)
    return item


def _validate_config(config: Any) -> None:
    item = _record(
        config,
        {"gravity_mps2", "gravity_tolerance_mps2", "gravity_correction_gain_s"},
        "estimator_configuration",
    )
    if item != {
        "gravity_mps2": 9.80665,
        "gravity_tolerance_mps2": 0.5,
        "gravity_correction_gain_s": 3.0,
    }:
        raise LayerAResultSchemaError("estimator configuration differs from frozen inputs")


def _validate_environment(value: Any) -> None:
    item = _record(
        value, {"python_version", "platform", "dependencies", "sha256"}, "environment_fingerprint"
    )
    if not isinstance(item["python_version"], str) or not item["python_version"]:
        raise LayerAResultSchemaError("Python version missing")
    if not isinstance(item["platform"], str) or not item["platform"]:
        raise LayerAResultSchemaError("platform missing")
    dependencies = item["dependencies"]
    if (
        type(dependencies) is not list
        or len(dependencies) != 3
        or any(type(entry) is not list or len(entry) != 2 for entry in dependencies)
        or [entry[0] for entry in dependencies] != ["numpy", "PyYAML", "scipy"]
        or any(not isinstance(entry[1], str) or not entry[1] for entry in dependencies[:2])
    ):
        raise LayerAResultSchemaError("environment dependency identity incomplete")
    _hex(item["sha256"], 64, "environment sha256")
    expected = _digest({key: item[key] for key in ("python_version", "platform", "dependencies")})
    if item["sha256"] != expected:
        raise LayerAResultSchemaError("environment fingerprint hash mismatch")


def _validate_analysis(analysis: Any, cases: dict[str, Any]) -> None:
    item = _record(analysis, {"input_parity", "case_results", "criterion_evaluation"}, "analysis")
    parity = _record(item["input_parity"], _PARITY_KEYS, "input_parity")
    if any(type(value) is not bool for value in parity.values()):
        raise LayerAResultSchemaError("parity fields must be Boolean")
    a1_events = cases[A1]["event_records"]
    a2_events = cases[A2]["event_records"]
    actual_parity = {
        "timestamps_identical": all(
            left["timestamp"] == right["timestamp"]
            for left, right in zip(a1_events, a2_events, strict=True)
        ),
        "gyro_identical": all(
            left["angular_velocity_body_radps"] == right["angular_velocity_body_radps"]
            for left, right in zip(a1_events, a2_events, strict=True)
        ),
        "specific_force_norms_identical": all(
            abs(left["snapshot"]["specific_force_norm"] - right["snapshot"]["specific_force_norm"])
            <= 1e-10
            for left, right in zip(a1_events, a2_events, strict=True)
        ),
        "t0_measurement_identical": (
            a1_events[0]["timestamp"] == a2_events[0]["timestamp"]
            and a1_events[0]["angular_velocity_body_radps"]
            == a2_events[0]["angular_velocity_body_radps"]
            and a1_events[0]["specific_force_body_mps2"] == a2_events[0]["specific_force_body_mps2"]
        ),
        "estimator_parameters_identical": (
            cases[A1]["estimator_configuration"] == cases[A2]["estimator_configuration"]
        ),
        "event_counts_identical": len(a1_events) == len(a2_events),
        "initialization_lifecycle_identical": (
            [event["event_kind"] for event in a1_events]
            == [event["event_kind"] for event in a2_events]
        ),
    }
    if parity != actual_parity:
        raise LayerAResultSchemaError("parity audit differs from recorded inputs")
    case_results = _record(item["case_results"], set(CASE_IDS), "case_results")
    for case_id in CASE_IDS:
        result = _record(
            case_results[case_id],
            {"formula_checker", "roll_applicability", "frozen_outputs"},
            "case_result",
        )
        checker = _record(
            result["formula_checker"],
            {"checked_update_count", "failure_count", "max_abs_residual", "pass"},
            "formula_checker",
        )
        checked = checker["checked_update_count"]
        failures = checker["failure_count"]
        gate_count = sum(
            event["snapshot"]["correction_gate_pass"] is True
            for event in cases[case_id]["event_records"][1:]
        )
        _integer(checked, gate_count, "checked_update_count")
        _integer(failures, None, "failure_count")
        if (
            failures > checked
            or type(checker["pass"]) is not bool
            or checker["pass"] != (failures == 0)
        ):
            raise LayerAResultSchemaError("formula checker summary inconsistent")
        _finite(checker["max_abs_residual"], "max_abs_residual", nonnegative=True)
        roll = _record(result["roll_applicability"], {"applicable", "reason"}, "roll_applicability")
        if type(roll["applicable"]) is not bool or (
            (roll["applicable"] and roll["reason"] is not None)
            or (
                not roll["applicable"]
                and (not isinstance(roll["reason"], str) or not roll["reason"])
            )
        ):
            raise LayerAResultSchemaError("roll applicability requires an explicit reason")
        outputs = _record(
            result["frozen_outputs"],
            {
                "terminal_attitude_error_rad",
                "terminal_roll_error_rad",
                "signed_cumulative_correction_roll_rad",
                "absolute_correction_variation_total_rad",
                "correction_direction_consistency",
                "gate_pass_count",
                "roll_correction_increments_rad",
            },
            "frozen_outputs",
        )
        _finite(
            outputs["terminal_attitude_error_rad"], "terminal_attitude_error_rad", nonnegative=True
        )
        _integer(outputs["gate_pass_count"], gate_count, "gate_pass_count")
        if roll["applicable"]:
            _finite(outputs["terminal_roll_error_rad"], "terminal_roll_error_rad")
            _finite(
                outputs["signed_cumulative_correction_roll_rad"],
                "signed_cumulative_correction_roll_rad",
            )
            _finite(
                outputs["absolute_correction_variation_total_rad"],
                "absolute_correction_variation_total_rad",
                nonnegative=True,
            )
            if type(outputs["correction_direction_consistency"]) is not bool:
                raise LayerAResultSchemaError("correction direction consistency missing")
            increments = outputs["roll_correction_increments_rad"]
            if type(increments) is not list or len(increments) != 200:
                raise LayerAResultSchemaError("200 roll correction increments required")
            values = [_finite(value, "roll correction increment") for value in increments]
            if (
                abs(sum(values) - outputs["signed_cumulative_correction_roll_rad"]) > 1e-9
                or abs(
                    sum(abs(value) for value in values)
                    - outputs["absolute_correction_variation_total_rad"]
                )
                > 1e-9
            ):
                raise LayerAResultSchemaError("roll correction totals mismatch increments")
        elif any(
            outputs[name] is not None
            for name in (
                "terminal_roll_error_rad",
                "signed_cumulative_correction_roll_rad",
                "absolute_correction_variation_total_rad",
                "correction_direction_consistency",
                "roll_correction_increments_rad",
            )
        ):
            raise LayerAResultSchemaError("inapplicable roll budget must be null")
    criteria = _record(
        item["criterion_evaluation"],
        {
            "input_parity_pass",
            "formula_consistency_pass",
            "sustained_negative_correction_pass",
            "terminal_error_gap_pass",
            "final_status",
        },
        "criterion_evaluation",
    )
    if any(
        type(criteria[name]) is not bool
        for name in (
            "input_parity_pass",
            "formula_consistency_pass",
            "sustained_negative_correction_pass",
            "terminal_error_gap_pass",
        )
    ):
        raise LayerAResultSchemaError("criterion flags must be Boolean")
    if criteria["input_parity_pass"] != all(parity.values()):
        raise LayerAResultSchemaError("parity criterion disagrees with parity audit")
    formula_pass = all(
        case_results[case_id]["formula_checker"]["pass"]
        and case_results[case_id]["formula_checker"]["checked_update_count"] == 200
        for case_id in CASE_IDS
    )
    if criteria["formula_consistency_pass"] != formula_pass:
        raise LayerAResultSchemaError("formula criterion disagrees with checker summaries")
    gap = (
        case_results[A2]["frozen_outputs"]["terminal_attitude_error_rad"]
        - case_results[A1]["frozen_outputs"]["terminal_attitude_error_rad"]
        >= 0.01
    )
    if criteria["terminal_error_gap_pass"] != gap:
        raise LayerAResultSchemaError("terminal gap criterion disagrees with outputs")
    a2 = case_results[A2]
    if a2["roll_applicability"]["applicable"]:
        increments = a2["frozen_outputs"]["roll_correction_increments_rad"]
        sustained = all(total < 0.0 for total in accumulate(increments))
        if criteria["sustained_negative_correction_pass"] != sustained:
            raise LayerAResultSchemaError(
                "negative accumulation criterion disagrees with increments"
            )
    elif criteria["sustained_negative_correction_pass"]:
        raise LayerAResultSchemaError("roll-inapplicable case cannot pass accumulation criterion")
    status = criteria["final_status"]
    if status not in ("SUPPORTED", "NOT_SUPPORTED", "UNRESOLVED"):
        raise LayerAResultSchemaError("unknown criterion status")
    if status == "SUPPORTED" and (
        not all(
            criteria[name]
            for name in (
                "input_parity_pass",
                "formula_consistency_pass",
                "sustained_negative_correction_pass",
                "terminal_error_gap_pass",
            )
        )
        or not a2["roll_applicability"]["applicable"]
        or not a2["frozen_outputs"]["correction_direction_consistency"]
    ):
        raise LayerAResultSchemaError("SUPPORTED contradicts parity, formula, or roll audit")


def validate_layer_a_result(value: Any) -> dict[str, Any]:
    """Validate complete records before publication, without changing them."""
    item = _record(value, _TOP_KEYS, "Layer A result")
    if item["schema_version"] != SCHEMA_VERSION or item["experiment_type"] != EXPERIMENT_TYPE:
        raise LayerAResultSchemaError("wrong Layer A schema version or experiment type")
    experiment_id = item["experiment_id"]
    if (
        type(experiment_id) is not str
        or _ID_PATTERN.fullmatch(experiment_id) is None
        or experiment_id in (".", "..")
    ):
        raise LayerAResultSchemaError("unsafe or missing experiment id")
    _hex(item["created_by_commit"], 40, "created_by_commit")
    if item["created_by_commit"] == HARNESS_COMMIT:
        raise LayerAResultSchemaError("persistence commit must follow harness commit")
    if (
        item["harness_commit"] != HARNESS_COMMIT
        or item["instrumentation_commit"] != INSTRUMENTATION_COMMIT
    ):
        raise LayerAResultSchemaError("frozen source commit identity missing")
    if item["instrumentation_source_sha256"] != INSTRUMENTATION_SOURCE_SHA256:
        raise LayerAResultSchemaError("instrumentation source digest mismatch")
    if (
        item["criterion_identity"] != CRITERION_IDENTITY
        or item["parent_protocol_identity"] != PARENT_PROTOCOL_IDENTITY
    ):
        raise LayerAResultSchemaError("criterion or parent protocol identity mismatch")
    _validate_environment(item["environment_fingerprint"])
    _validate_config(item["estimator_configuration"])
    descriptors = _record(item["descriptors"], set(CASE_IDS), "descriptors")
    cases = _record(item["cases"], set(CASE_IDS), "cases")
    for case_id in CASE_IDS:
        descriptor = _record(descriptors[case_id], {"descriptor", "descriptor_hash"}, "descriptor")
        if (
            descriptor["descriptor_hash"] != DESCRIPTOR_HASHES[case_id]
            or _digest(descriptor["descriptor"]) != descriptor["descriptor_hash"]
        ):
            raise LayerAResultSchemaError("frozen descriptor hash mismatch")
        case = validate_case(cases[case_id], case_id)
        if (
            case["descriptor"] != descriptor["descriptor"]
            or case["descriptor_hash"] != descriptor["descriptor_hash"]
        ):
            raise LayerAResultSchemaError("case descriptor differs from top-level identity")
        if case["estimator_configuration"] != item["estimator_configuration"]:
            raise LayerAResultSchemaError("case estimator configuration differs")
    _validate_analysis(item["analysis"], cases)
    canonical_json_bytes(item)
    return item
