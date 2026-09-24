"""Two-boundary initialization checks for a future formal estimated arm."""

from __future__ import annotations

from dataclasses import dataclass

from core.contracts import (
    ControllerObservation,
    ImuMeasurement,
    ObservationProviderStatus,
    ObservationSource,
)
from simulation.clock import SimulationStep
from simulation.runner import SensorContext

__all__ = [
    "InitialMeasurementProvenance",
    "validate_first_control_initialization",
    "validate_t0_measurement",
]


@dataclass(frozen=True, slots=True)
class InitialMeasurementProvenance:
    """Facts about the actual t0 sensor sample passed to the estimator."""

    source: ObservationSource
    physics_step_index: int
    committed_state_step_index: int
    held_input_step_index: int
    measurement_timestamp: float
    measurement_type: type


def validate_t0_measurement(
    *, context: SensorContext, measurement: object
) -> InitialMeasurementProvenance:
    """Reject a truth object or any sample outside the frozen t0 boundary."""
    if (
        context.source is not ObservationSource.ESTIMATED
        or context.physics_step_index != 0
        or context.committed_state_step_index != 0
        or context.held_input_step_index != -1
        or context.time_s != 0.0
    ):
        raise ValueError("formal estimator initialization requires the committed t0 context")
    if type(measurement) is not ImuMeasurement:
        raise TypeError("formal estimator initialization requires an IMU measurement")
    if measurement.time_s != context.time_s:
        raise ValueError("formal initial IMU timestamp must equal t0")
    return InitialMeasurementProvenance(
        source=context.source,
        physics_step_index=context.physics_step_index,
        committed_state_step_index=context.committed_state_step_index,
        held_input_step_index=context.held_input_step_index,
        measurement_timestamp=measurement.time_s,
        measurement_type=type(measurement),
    )


def validate_first_control_initialization(
    *,
    estimator_status: ObservationProviderStatus,
    provenance: InitialMeasurementProvenance | None,
    observation: object,
    control_step: SimulationStep,
) -> None:
    """Require t0 IMU initialization before the first controller invocation."""
    if estimator_status is not ObservationProviderStatus.READY:
        raise ValueError("formal first control requires an initialized estimator")
    if provenance is None or (
        provenance.source is not ObservationSource.ESTIMATED
        or provenance.physics_step_index != 0
        or provenance.committed_state_step_index != 0
        or provenance.held_input_step_index != -1
        or provenance.measurement_timestamp != 0.0
        or provenance.measurement_type is not ImuMeasurement
    ):
        raise ValueError("formal first control lacks valid t0 IMU provenance")
    if (
        control_step.step_index != 0
        or control_step.time_s != 0.0
        or not isinstance(observation, ControllerObservation)
        or observation.source is not ObservationSource.ESTIMATED
        or observation.timestamp != provenance.measurement_timestamp
        or observation.sample_index != provenance.physics_step_index
    ):
        raise ValueError("formal first control lacks the matching t0 observation")
