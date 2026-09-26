"""Read-only Layer B join of executed snapshots and committed sensor contexts."""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any

import numpy as np

from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopResult
from experiments.simulation.estimator_diagnostic_schema import validate_diagnostic_event


@dataclass(frozen=True, slots=True)
class LayerBDiagnosticEvent:
    timestamp: float
    sample_index: int
    event_kind: str
    committed_state_step_index: int
    held_input_step_index: int
    specific_force_body_mps2: tuple[float, float, float]
    specific_force_norm: float
    angular_velocity_body_radps: tuple[float, float, float]
    dt_s: float | None
    corrected_gyro_body_radps: tuple[float, float, float]
    q_pred_wb: tuple[float, ...] | None
    predicted_up_body: tuple[float, ...] | None
    measured_specific_force_direction_body: tuple[float, ...] | None
    correction_gate_pass: bool | None
    gate_reason: str
    alignment_error_body: tuple[float, ...] | None
    correction_fraction: float | None
    delta_q_body: tuple[float, ...] | None
    q_after_correction_wb: tuple[float, float, float, float]
    truth_q_wb: tuple[float, float, float, float]
    truth_acceleration_world_mps2: tuple[float, float, float]

    def to_record(self) -> dict[str, Any]:
        return {
            field.name: (
                list(value) if isinstance(value := getattr(self, field.name), tuple) else value
            )
            for field in fields(self)
        }


def _vector(value: np.ndarray | None) -> tuple[float, ...] | None:
    return tuple(float(x) for x in value) if value is not None else None


def collect_diagnostic_events(
    result: EstimatedAttitudeLoopResult,
) -> tuple[LayerBDiagnosticEvent, ...]:
    """Consume existing records; never call IMU, dynamics, or estimator again."""
    if len(result.contexts) != len(result.diagnostic_events):
        raise ValueError("every sensor context requires one executed diagnostic event")
    events: list[LayerBDiagnosticEvent] = []
    for context, diagnostic in zip(result.contexts, result.diagnostic_events, strict=True):
        snapshot = diagnostic.snapshot
        validate_diagnostic_event(snapshot=snapshot, context=context)
        if (
            diagnostic.committed_state_step_index != context.committed_state_step_index
            or diagnostic.held_input_step_index != context.held_input_step_index
        ):
            raise ValueError("diagnostic provenance mismatch")
        index = snapshot.sample_index
        if index is None:
            raise ValueError("Layer B requires committed sample index")
        events.append(LayerBDiagnosticEvent(
            timestamp=snapshot.timestamp,
            sample_index=index,
            event_kind=snapshot.event_kind,
            committed_state_step_index=diagnostic.committed_state_step_index,
            held_input_step_index=diagnostic.held_input_step_index,
            specific_force_body_mps2=tuple(snapshot.specific_force_body_mps2),
            specific_force_norm=snapshot.specific_force_norm,
            angular_velocity_body_radps=tuple(snapshot.angular_velocity_body_radps),
            dt_s=snapshot.dt_s,
            corrected_gyro_body_radps=tuple(snapshot.corrected_gyro_body_radps),
            q_pred_wb=_vector(snapshot.q_pred_wb),
            predicted_up_body=_vector(snapshot.predicted_up_body),
            measured_specific_force_direction_body=_vector(
                snapshot.measured_specific_force_direction_body
            ),
            correction_gate_pass=snapshot.correction_gate_pass,
            gate_reason=snapshot.gate_reason,
            alignment_error_body=_vector(snapshot.alignment_error_body),
            correction_fraction=snapshot.correction_fraction,
            delta_q_body=_vector(snapshot.delta_q_body),
            q_after_correction_wb=tuple(snapshot.q_after_correction_wb),
            truth_q_wb=tuple(context.state.attitude_wb),
            truth_acceleration_world_mps2=tuple(context.acceleration_world_mps2),
        ))
    return tuple(events)


def validate_event_sequence(
    events: tuple[LayerBDiagnosticEvent, ...], *, full_horizon: bool = True,
) -> None:
    expected_count = 1000 if full_horizon else len(events)
    if len(events) != expected_count or not events:
        raise ValueError("Layer B sensor event count mismatch")
    for ordinal, event in enumerate(events):
        index = 10 * ordinal
        if (
            event.sample_index != index
            or event.committed_state_step_index != index
            or event.held_input_step_index != index - 1
            or event.timestamp != 0.01 * ordinal
            or event.event_kind != ("INITIALIZE" if ordinal == 0 else "UPDATE")
            or (ordinal == 0 and event.dt_s is not None)
            or (ordinal > 0 and event.dt_s != 0.01)
        ):
            raise ValueError(f"Layer B sensor event provenance mismatch at {ordinal}")
