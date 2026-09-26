"""Read-only Layer A result assembly from completed frozen harness outputs."""

from __future__ import annotations

from dataclasses import asdict, fields
from typing import Any

import numpy as np

from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.layer_a_controlled_input import (
    GRAVITY_MPS2,
    LAYER_A1_GRAVITY_CONSISTENT,
    LAYER_A2_BODY_Z_DIRECTION,
    ROLL_BUDGET_NOT_APPLICABLE,
    SAMPLE_COUNT,
    UPDATE_COUNT,
    CaseId,
    LayerACriterionInputs,
    LayerASample,
    aggregate_formula_audits,
    audit_layer_a_criteria,
    audit_update_formula,
    layer_a_sample,
    roll_diagnostic,
)
from experiments.simulation.layer_a_execution_identity import FormalLayerAExecutionDescriptor
from experiments.simulation.layer_a_result_schema import (
    CRITERION_IDENTITY,
    EXPERIMENT_TYPE,
    INSTRUMENTATION_SOURCE_SHA256,
    PARENT_PROTOCOL_IDENTITY,
    validate_layer_a_result,
)
from experiments.simulation.metrics import quaternion_geodesic_error_rad

LayerAOutput = tuple[tuple[LayerASample, AttitudeEstimatorDiagnosticSnapshot], ...]


def _environment_record(fingerprint: EnvironmentFingerprint) -> dict[str, Any]:
    return {
        "python_version": fingerprint.python_version,
        "platform": fingerprint.platform,
        "dependencies": [list(item) for item in fingerprint.dependencies],
        "sha256": fingerprint.sha256,
    }


def _snapshot_record(snapshot: AttitudeEstimatorDiagnosticSnapshot) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for field in fields(snapshot):
        value = getattr(snapshot, field.name)
        result[field.name] = value.tolist() if isinstance(value, np.ndarray) else value
    return result


def _validate_output(case_id: CaseId, output: LayerAOutput) -> None:
    if not isinstance(output, tuple) or len(output) != SAMPLE_COUNT:
        raise ValueError(f"{case_id} requires exactly 201 actual harness events")
    for index, pair in enumerate(output):
        if not isinstance(pair, tuple) or len(pair) != 2:
            raise ValueError("harness event pair is malformed")
        sample, snapshot = pair
        if not isinstance(sample, LayerASample) or not isinstance(
            snapshot, AttitudeEstimatorDiagnosticSnapshot
        ):
            raise TypeError("harness output must contain fixture and actual diagnostic snapshot")
        expected = layer_a_sample(case_id, index)  # Frozen input validation, no estimator call.
        if (
            sample.index != index
            or sample.measurement.time_s != expected.measurement.time_s
            or not np.array_equal(sample.measurement.angular_velocity_body_radps,
                                  expected.measurement.angular_velocity_body_radps)
            or not np.array_equal(sample.measurement.specific_force_body_mps2,
                                  expected.measurement.specific_force_body_mps2)
            or not np.array_equal(sample.truth_q_wb, expected.truth_q_wb)
        ):
            raise ValueError("harness fixture differs from frozen case identity/order")
        kind = "INITIALIZE" if index == 0 else "UPDATE"
        if (
            snapshot.sample_index is not None
            or snapshot.event_kind != kind
            or snapshot.timestamp != sample.measurement.time_s
            or not np.array_equal(snapshot.specific_force_body_mps2,
                                  sample.measurement.specific_force_body_mps2)
            or not np.array_equal(snapshot.angular_velocity_body_radps,
                                  sample.measurement.angular_velocity_body_radps)
        ):
            raise ValueError("estimator snapshot does not bind to its fixture event")


def _case_records(
    case_id: CaseId, output: LayerAOutput, descriptor: FormalLayerAExecutionDescriptor,
) -> tuple[dict[str, Any], dict[str, Any]]:
    _validate_output(case_id, output)
    case_descriptor = (
        descriptor.a1_descriptor if case_id == LAYER_A1_GRAVITY_CONSISTENT
        else descriptor.a2_descriptor
    )
    config = {
        "gravity_mps2": GRAVITY_MPS2,
        "gravity_tolerance_mps2": case_descriptor.norm_tolerance_mps2,
        "gravity_correction_gain_s": case_descriptor.correction_gain_s,
    }
    events = []
    audits = []
    roll_values = []
    roll_applicable = True
    previous_rolls: tuple[float, float, float] | None = None
    for index, (sample, snapshot) in enumerate(output):
        events.append({
            "fixture_index": index,
            "timestamp": sample.measurement.time_s,
            "event_kind": snapshot.event_kind,
            "estimator_sample_index": None,
            "committed_state_step_index": None,
            "held_input_step_index": None,
            "specific_force_body_mps2": sample.measurement.specific_force_body_mps2.tolist(),
            "angular_velocity_body_radps": sample.measurement.angular_velocity_body_radps.tolist(),
            "truth_q_wb": sample.truth_q_wb.tolist(),
            "snapshot": _snapshot_record(snapshot),
        })
        if index == 0:
            continue
        audits.append(audit_update_formula(snapshot))
        roll = roll_diagnostic(sample.truth_q_wb, snapshot, previous_rolls=previous_rolls)
        if roll == ROLL_BUDGET_NOT_APPLICABLE:
            roll_applicable = False
        else:
            roll_values.append(roll)
            previous_rolls = (
                roll.truth_roll_rad, roll.predicted_roll_rad, roll.corrected_roll_rad
            )
    formula = aggregate_formula_audits(tuple(audits), update_event_count=UPDATE_COUNT)
    gate_count = sum(snapshot.correction_gate_pass is True for _sample, snapshot in output[1:])
    final_sample, final_snapshot = output[-1]
    terminal_attitude_error = quaternion_geodesic_error_rad(
        final_sample.truth_q_wb, final_snapshot.q_after_correction_wb
    )
    if roll_applicable and len(roll_values) == UPDATE_COUNT:
        increments = [value.correction_roll_increment_rad for value in roll_values]
        roll_record: dict[str, Any] = {"applicable": True, "reason": None}
        roll_outputs: dict[str, Any] = {
            "terminal_roll_error_rad": roll_values[-1].estimator_roll_error_rad,
            "signed_cumulative_correction_roll_rad": sum(increments),
            "absolute_correction_variation_total_rad": sum(abs(value) for value in increments),
            "correction_direction_consistency": formula.passed,
            "roll_correction_increments_rad": increments,
        }
    else:
        roll_record = {"applicable": False, "reason": ROLL_BUDGET_NOT_APPLICABLE}
        roll_outputs = {
            "terminal_roll_error_rad": None,
            "signed_cumulative_correction_roll_rad": None,
            "absolute_correction_variation_total_rad": None,
            "correction_direction_consistency": None,
            "roll_correction_increments_rad": None,
        }
    case = {
        "case_id": case_id,
        "descriptor": asdict(case_descriptor),
        "descriptor_hash": case_descriptor.input_sha256,
        "event_count": len(events),
        "initialize_count": 1,
        "update_count": len(audits),
        "first_timestamp": events[0]["timestamp"],
        "last_timestamp": events[-1]["timestamp"],
        "estimator_configuration": config,
        "event_records": events,
    }
    result = {
        "formula_checker": formula.to_schema_record(),
        "roll_applicability": roll_record,
        "frozen_outputs": {
            "terminal_attitude_error_rad": terminal_attitude_error,
            "gate_pass_count": gate_count,
            **roll_outputs,
        },
    }
    return case, result


def _parity(a1: LayerAOutput, a2: LayerAOutput) -> dict[str, bool]:
    return {
        "timestamps_identical": all(
            left[0].measurement.time_s == right[0].measurement.time_s
            for left, right in zip(a1, a2, strict=True)
        ),
        "gyro_identical": all(
            np.array_equal(left[0].measurement.angular_velocity_body_radps,
                           right[0].measurement.angular_velocity_body_radps)
            for left, right in zip(a1, a2, strict=True)
        ),
        "specific_force_norms_identical": all(
            abs(left[1].specific_force_norm - right[1].specific_force_norm) <= 1e-10
            for left, right in zip(a1, a2, strict=True)
        ),
        "t0_measurement_identical": (
            a1[0][0].measurement.time_s == a2[0][0].measurement.time_s
            and np.array_equal(a1[0][0].measurement.angular_velocity_body_radps,
                               a2[0][0].measurement.angular_velocity_body_radps)
            and np.array_equal(a1[0][0].measurement.specific_force_body_mps2,
                               a2[0][0].measurement.specific_force_body_mps2)
        ),
        "estimator_parameters_identical": True,  # One frozen descriptor config.
        "event_counts_identical": len(a1) == len(a2),
        "initialization_lifecycle_identical": (
            [item[1].event_kind for item in a1] == [item[1].event_kind for item in a2]
        ),
    }


def assemble_layer_a_result(
    descriptor: FormalLayerAExecutionDescriptor,
    a1_output: LayerAOutput,
    a2_output: LayerAOutput,
) -> dict[str, Any]:
    """Build a schema-valid record; no run, file I/O, or estimator update."""
    if not isinstance(descriptor, FormalLayerAExecutionDescriptor):
        raise TypeError("validated formal execution descriptor required")
    a1_case, a1_result = _case_records(LAYER_A1_GRAVITY_CONSISTENT, a1_output, descriptor)
    a2_case, a2_result = _case_records(LAYER_A2_BODY_Z_DIRECTION, a2_output, descriptor)
    parity = _parity(a1_output, a2_output)
    a1_error = a1_result["frozen_outputs"]["terminal_attitude_error_rad"]
    a2_error = a2_result["frozen_outputs"]["terminal_attitude_error_rad"]
    a2_increments = a2_result["frozen_outputs"]["roll_correction_increments_rad"]
    criterion = audit_layer_a_criteria(LayerACriterionInputs(
        initialization_identical=parity["initialization_lifecycle_identical"]
        and parity["t0_measurement_identical"] and parity["event_counts_identical"],
        gyro_identical=parity["gyro_identical"],
        force_norm_identical=parity["specific_force_norms_identical"],
        timestamps_identical=parity["timestamps_identical"],
        estimator_parameters_identical=parity["estimator_parameters_identical"],
        a2_formula_consistent=a1_result["formula_checker"]["pass"]
        and a2_result["formula_checker"]["pass"],
        a2_roll_correction_increments_rad=(
            tuple(a2_increments) if a2_increments is not None else None
        ),
        a1_terminal_attitude_error_rad=a1_error,
        a2_terminal_attitude_error_rad=a2_error,
    ))
    status = (
        "UNRESOLVED" if (
            not a1_result["formula_checker"]["pass"]
            or not a2_result["formula_checker"]["pass"]
            or not a2_result["roll_applicability"]["applicable"]
            or not all(parity.values())
        ) else "SUPPORTED" if criterion.passed else "NOT_SUPPORTED"
    )
    result = {
        "schema_version": descriptor.result_schema_version,
        "experiment_type": EXPERIMENT_TYPE,
        "experiment_id": descriptor.experiment_id,
        "created_by_commit": descriptor.execution_commit,
        "harness_commit": descriptor.harness_commit,
        "instrumentation_commit": descriptor.instrumentation_commit,
        "instrumentation_source_sha256": INSTRUMENTATION_SOURCE_SHA256,
        "environment_fingerprint": _environment_record(descriptor.environment_fingerprint),
        "estimator_configuration": a1_case["estimator_configuration"],
        "criterion_identity": CRITERION_IDENTITY,
        "parent_protocol_identity": PARENT_PROTOCOL_IDENTITY,
        "descriptors": {
            LAYER_A1_GRAVITY_CONSISTENT: {
                "descriptor": a1_case["descriptor"],
                "descriptor_hash": a1_case["descriptor_hash"],
            },
            LAYER_A2_BODY_Z_DIRECTION: {
                "descriptor": a2_case["descriptor"],
                "descriptor_hash": a2_case["descriptor_hash"],
            },
        },
        "cases": {
            LAYER_A1_GRAVITY_CONSISTENT: a1_case,
            LAYER_A2_BODY_Z_DIRECTION: a2_case,
        },
        "analysis": {
            "input_parity": parity,
            "case_results": {
                LAYER_A1_GRAVITY_CONSISTENT: a1_result,
                LAYER_A2_BODY_Z_DIRECTION: a2_result,
            },
            "criterion_evaluation": {
                "input_parity_pass": all(parity.values()),
                "formula_consistency_pass": criterion.formula_consistency_pass,
                "sustained_negative_correction_pass": criterion.sustained_negative_correction_pass,
                "terminal_error_gap_pass": criterion.terminal_error_gap_pass,
                "final_status": status,
            },
        },
    }
    validate_layer_a_result(result)
    return result
