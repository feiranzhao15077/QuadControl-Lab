"""Exact diagnostic interval contract, independent of plant and estimator execution."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from typing import Any

import pytest

from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.layer_b_diagnostic import (
    LayerBDiagnosticEvent,
    validate_event_dt_semantics,
    validate_event_sequence,
)
from experiments.simulation.layer_b_equivalence import ROW_FIELDS, LayerBReplayEquivalenceChecker
from experiments.simulation.layer_b_identity import (
    PARENT_ENVIRONMENT,
    PARENT_HASHES,
    build_descriptor,
)
from experiments.simulation.layer_b_schema import validate_layer_b_result


def _event(ordinal: int) -> LayerBDiagnosticEvent:
    timestamp = 0.01 * ordinal
    previous = 0.01 * (ordinal - 1)
    return LayerBDiagnosticEvent(
        timestamp=timestamp, sample_index=10 * ordinal,
        event_kind="INITIALIZE" if ordinal == 0 else "UPDATE",
        committed_state_step_index=10 * ordinal, held_input_step_index=10 * ordinal - 1,
        specific_force_body_mps2=(0.0, 0.0, 9.80665), specific_force_norm=9.80665,
        angular_velocity_body_radps=(0.0, 0.0, 0.0),
        dt_s=None if ordinal == 0 else timestamp - previous,
        corrected_gyro_body_radps=(0.0, 0.0, 0.0),
        q_pred_wb=None if ordinal == 0 else (1.0, 0.0, 0.0, 0.0),
        predicted_up_body=None if ordinal == 0 else (0.0, 0.0, 1.0),
        measured_specific_force_direction_body=None if ordinal == 0 else (0.0, 0.0, 1.0),
        correction_gate_pass=None if ordinal == 0 else True,
        gate_reason="INITIALIZATION_NORM_ACCEPTED" if ordinal == 0 else "APPLIED",
        alignment_error_body=None if ordinal == 0 else (0.0, 0.0, 0.0),
        correction_fraction=None if ordinal == 0 else 0.01,
        delta_q_body=None if ordinal == 0 else (1.0, 0.0, 0.0, 0.0),
        q_after_correction_wb=(1.0, 0.0, 0.0, 0.0),
        truth_q_wb=(1.0, 0.0, 0.0, 0.0),
        truth_acceleration_world_mps2=(0.0, 0.0, 0.0),
    )


def _schema_record(events: tuple[LayerBDiagnosticEvent, ...]) -> dict[str, Any]:
    fingerprint = EnvironmentFingerprint(
        "3.11.9", "Windows-10-10.0.26200-SP0",
        (("numpy", "2.4.6"), ("PyYAML", "6.0.3"), ("scipy", "1.17.1")),
    )
    descriptor = build_descriptor(
        execution_commit="a" * 40, environment_fingerprint=fingerprint,
    )
    return {
        "schema_version": descriptor.result_schema_version,
        "experiment_id": descriptor.experiment_id,
        "execution_commit": descriptor.execution_commit,
        "protocol_commit": descriptor.protocol_commit,
        "instrumentation_commit": descriptor.instrumentation_commit,
        "diagnostic_schema_version": descriptor.diagnostic_schema_version,
        "parent_experiment_id": descriptor.parent_experiment_id,
        "parent_protocol_commit": descriptor.parent_protocol_commit,
        "parent_config_hash": descriptor.parent_config_hash,
        "parent_environment_fingerprint": PARENT_ENVIRONMENT,
        "parent_manifest_sha256": PARENT_HASHES["manifest.json"],
        "parent_ideal_sha256": PARENT_HASHES["IDEAL_BENCHMARK.json"],
        "parent_estimated_sha256": PARENT_HASHES["ESTIMATED_ATTITUDE_LOOP.json"],
        "environment_fingerprint": descriptor.payload()["environment_fingerprint"],
        "criterion_identity": descriptor.criterion_identity,
        "replay_equivalence": {
            "checked_row_count": 0, "checked_field_count": 0, "mismatch_count": 1,
            "first_mismatch_location": "TEST_ONLY", "per_field_mismatch": {"test": 1},
            "passed": False,
        },
        "replay_shared_record": {
            "metadata": {}, "experiment": {}, "initialization": {}, "audit": {}, "trajectory": [],
        },
        "diagnostic_events": [event.to_record() for event in events],
        "formula_audit": {"status": "UNRESOLVED"},
        "event_integrity": False,
        "B1_result": {"status": "UNRESOLVED"},
        "B2_result": {"status": "UNRESOLVED"},
        "B3_result": {"status": "UNRESOLVED"},
        "final_status": "UNRESOLVED",
    }


def test_first_five_exact_runtime_intervals() -> None:
    events = tuple(_event(ordinal) for ordinal in range(5))
    validate_event_sequence(events, full_horizon=False)
    assert events[0].timestamp == 0.0 and events[0].dt_s is None
    assert [event.dt_s for event in events[1:]] == [
        0.01, 0.01, 0.009999999999999998, 0.010000000000000002,
    ]
    assert events[3].dt_s != 0.01 and events[4].dt_s != 0.01


def test_wrong_t0_forged_interval_and_timestamp_order_fail() -> None:
    events = tuple(_event(ordinal) for ordinal in range(5))
    for broken in (
        (replace(events[0], dt_s=0.0), *events[1:]),
        (*events[:3], replace(events[3], dt_s=0.01), events[4]),
        (*events[:3], replace(events[3], dt_s=None), events[4]),
    ):
        with pytest.raises(ValueError, match="dt_s"):
            validate_event_sequence(tuple(broken), full_horizon=False)
    with pytest.raises(ValueError, match="dt_s"):
        validate_event_dt_semantics(timestamp=0.02, previous_timestamp=0.02, dt_s=0.0)


def test_persisted_schema_uses_shared_dt_contract() -> None:
    events = tuple(_event(ordinal) for ordinal in range(5))
    record = json.loads(json.dumps(_schema_record(events)))
    validate_layer_b_result(record)
    record["diagnostic_events"][3]["dt_s"] = 0.01
    with pytest.raises(ValueError, match="dt_s"):
        validate_layer_b_result(record)
    record = _schema_record(events)
    record["diagnostic_events"][0]["dt_s"] = 0.0
    with pytest.raises(ValueError, match="dt_s"):
        validate_layer_b_result(record)


def test_full_1000_event_arithmetic_contract_without_simulation() -> None:
    events = tuple(_event(ordinal) for ordinal in range(1000))
    validate_event_sequence(events)
    assert len(events) == 1000
    assert events[-1].timestamp == 9.99
    assert not any(event.timestamp == 10.0 for event in events)


def test_parent_equivalence_still_rejects_exact_numeric_change() -> None:
    assert len(ROW_FIELDS) == 20
    parent_row = dict.fromkeys(ROW_FIELDS)
    parent_row["timestamp"] = 0.001
    parent_rows = [parent_row] * 10000
    parent = {
        "trajectory": parent_rows, "metadata": {}, "initialization": {},
        "experiment": {}, "audit": {},
    }
    replay_rows = list(parent_rows)
    replay_rows[0] = {**parent_row, "timestamp": math.nextafter(0.001, math.inf)}
    replay = {**parent, "trajectory": replay_rows}
    audit = LayerBReplayEquivalenceChecker.compare(parent, replay)
    assert audit.checked_row_count == 10000
    assert not audit.passed
    assert audit.first_mismatch_location == "trajectory[0].timestamp"
