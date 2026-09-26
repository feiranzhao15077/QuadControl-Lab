"""Assemble only completed Layer B replay logs and already executed diagnostics."""

from __future__ import annotations

from dataclasses import asdict
from typing import Any

from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot
from experiments.simulation.layer_b_analysis import (
    evaluate_b1,
    evaluate_formula,
    evaluate_roll_budget,
    final_status,
)
from experiments.simulation.layer_b_diagnostic import (
    LayerBDiagnosticEvent,
    validate_event_sequence,
)
from experiments.simulation.layer_b_equivalence import LayerBEquivalenceAudit
from experiments.simulation.layer_b_identity import (
    PARENT_ENVIRONMENT,
    PARENT_HASHES,
    LayerBExecutionDescriptor,
)
from experiments.simulation.layer_b_schema import validate_layer_b_result


def _unresolved() -> dict[str, str]:
    return {"status": "UNRESOLVED"}


def assemble_layer_b_result(
    *, descriptor: LayerBExecutionDescriptor, replay_shared_record: dict[str, Any],
    events: tuple[LayerBDiagnosticEvent, ...],
    snapshots: tuple[AttitudeEstimatorDiagnosticSnapshot, ...],
    equivalence: LayerBEquivalenceAudit, test_only: bool = False,
) -> dict[str, Any]:
    """No estimator update, physical step, parent regeneration, or file I/O."""
    if not isinstance(descriptor, LayerBExecutionDescriptor):
        raise TypeError("immutable Layer B descriptor required")
    try:
        validate_event_sequence(events, full_horizon=not test_only)
        event_integrity = len(events) == len(snapshots) and not test_only
    except ValueError:
        event_integrity = False
    formula = _unresolved()
    b1: dict[str, Any] = _unresolved()
    b2: dict[str, Any] = _unresolved()
    b3: dict[str, Any] = _unresolved()
    if equivalence.passed and event_integrity:
        formula = evaluate_formula(snapshots)
        if formula["status"] == "PASS":
            b1 = evaluate_b1(events)
            b2, b3 = evaluate_roll_budget(events, snapshots)
    status = final_status(
        equivalence=equivalence.passed, event_integrity=event_integrity,
        formula=formula, b1=b1, b2=b2, b3=b3,
    )
    record = {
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
        "environment_fingerprint": asdict(descriptor.environment_fingerprint)
        | {"sha256": descriptor.environment_fingerprint.sha256},
        "criterion_identity": descriptor.criterion_identity,
        "replay_equivalence": equivalence.to_record(),
        "replay_shared_record": replay_shared_record,
        "diagnostic_events": [event.to_record() for event in events],
        "formula_audit": formula,
        "event_integrity": event_integrity,
        "B1_result": b1, "B2_result": b2, "B3_result": b3,
        "final_status": status,
    }
    return validate_layer_b_result(record)
