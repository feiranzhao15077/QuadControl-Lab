"""Stable cross-layer contracts shared without introducing upward dependencies."""

from __future__ import annotations

from core.contracts.actuator import (
    ActuatorDecision,
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ActuatorFailureReason,
    ActuatorPolicyProtocol,
)
from core.contracts.actuator_policy import V1ActuatorPolicy
from core.contracts.consumer_observation_adapter import (
    ConsumerObservationAdapter,
    ConsumerObservationAdapterResult,
    ConsumerStateView,
)
from core.contracts.measurement import ImuMeasurement
from core.contracts.observation import (
    ATTITUDE_INNER_LOOP,
    FULL_STATE_OUTER_LOOP,
    ConsumerObservationProfile,
    ConsumerObservationRequirements,
    ControllerObservation,
    FieldValidity,
    ObservationField,
    ObservationProviderProtocol,
    ObservationProviderStatus,
    ObservationSource,
    ObservationValidity,
    observation_satisfies,
)

__all__ = [
    "ATTITUDE_INNER_LOOP",
    "FULL_STATE_OUTER_LOOP",
    "ActuatorDecision",
    "ActuatorDecisionContext",
    "ActuatorDecisionStatus",
    "ActuatorFailureReason",
    "ActuatorPolicyProtocol",
    "ConsumerObservationAdapter",
    "ConsumerObservationAdapterResult",
    "ConsumerObservationProfile",
    "ConsumerObservationRequirements",
    "ConsumerStateView",
    "ControllerObservation",
    "FieldValidity",
    "ImuMeasurement",
    "ObservationField",
    "ObservationProviderProtocol",
    "ObservationProviderStatus",
    "ObservationSource",
    "ObservationValidity",
    "V1ActuatorPolicy",
    "observation_satisfies",
]
