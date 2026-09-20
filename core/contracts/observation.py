"""Controller observation contracts frozen by D-064.

This module defines shared vocabulary only.  It does not read plant truth, consume sensor
measurements, estimate state, evaluate staleness, call a controller, or own simulation time.

``ControllerObservation.state`` intentionally reuses :class:`core.state.QuadState` as its
numerical structure.  The field is a controller-facing observation, not a declaration that
the value is plant truth; ``source`` preserves that provenance explicitly.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from math import isfinite
from typing import Protocol, TypeVar, runtime_checkable

from core.state import QuadState

__all__ = [
    "ControllerObservation",
    "ObservationProviderProtocol",
    "ObservationProviderStatus",
    "ObservationSource",
]

MeasurementT = TypeVar("MeasurementT", contravariant=True)


class ObservationSource(StrEnum):
    """Explicit provenance of a controller-facing observation (D-064)."""

    ESTIMATED = "ESTIMATED"
    IDEAL_BENCHMARK = "IDEAL_BENCHMARK"
    TEST_FAKE = "TEST_FAKE"


class ObservationProviderStatus(StrEnum):
    """Lifecycle states for a future observation provider.

    This enum and :meth:`can_transition_to` define the lifecycle contract only.  They do
    not implement a provider or advance any provider state.

    ``RESET`` is an explicit transitional state.  A reset provider returns to
    ``UNINITIALIZED`` before it can become ``READY`` again.  Self-transitions are allowed
    for stable statuses so repeated provider events do not require artificial state
    changes; repeated reset is idempotent.
    """

    UNINITIALIZED = "UNINITIALIZED"
    READY = "READY"
    STALE = "STALE"
    INVALID = "INVALID"
    RESET = "RESET"

    def can_transition_to(self, next_status: ObservationProviderStatus) -> bool:
        """Return whether ``self -> next_status`` is allowed by the frozen lifecycle."""
        if not isinstance(next_status, ObservationProviderStatus):
            raise TypeError("next_status must be an ObservationProviderStatus")
        return next_status in _ALLOWED_PROVIDER_TRANSITIONS[self]


@runtime_checkable
class ObservationProviderProtocol(Protocol[MeasurementT]):
    """Measurement-to-observation boundary frozen by D-066.

    A provider owns only the transformation from an explicit measurement to a committed
    controller observation. Implementations may hold estimator state, but they must not
    read plant truth, call a controller, advance simulation time, or silently fall back to
    ``IDEAL_BENCHMARK``. ``None`` represents the initialization case where no complete
    observation exists yet.
    """

    @property
    def status(self) -> ObservationProviderStatus:
        """Return the provider lifecycle status."""

    def update(
        self,
        measurement: MeasurementT,
        time_s: float,
    ) -> ControllerObservation | None:
        """Consume one measurement at explicit simulation time."""

    def reset(self) -> None:
        """Clear provider-owned state and return to the uninitialized lifecycle."""


_ALLOWED_PROVIDER_TRANSITIONS: dict[
    ObservationProviderStatus, frozenset[ObservationProviderStatus]
] = {
    ObservationProviderStatus.UNINITIALIZED: frozenset(
        {
            ObservationProviderStatus.UNINITIALIZED,
            ObservationProviderStatus.READY,
            ObservationProviderStatus.INVALID,
            ObservationProviderStatus.RESET,
        }
    ),
    ObservationProviderStatus.READY: frozenset(
        {
            ObservationProviderStatus.READY,
            ObservationProviderStatus.STALE,
            ObservationProviderStatus.INVALID,
            ObservationProviderStatus.RESET,
        }
    ),
    ObservationProviderStatus.STALE: frozenset(
        {
            ObservationProviderStatus.STALE,
            ObservationProviderStatus.READY,
            ObservationProviderStatus.INVALID,
            ObservationProviderStatus.RESET,
        }
    ),
    ObservationProviderStatus.INVALID: frozenset(
        {
            ObservationProviderStatus.INVALID,
            ObservationProviderStatus.RESET,
        }
    ),
    ObservationProviderStatus.RESET: frozenset(
        {
            ObservationProviderStatus.RESET,
            ObservationProviderStatus.UNINITIALIZED,
        }
    ),
}


@dataclass(frozen=True, slots=True)
class ControllerObservation:
    """Immutable complete-state observation accepted at the controller boundary.

    ``validity`` is whole-observation validity: ``True`` means every state component the
    current controller requires is available for use.  The object stores its simulation
    timestamp only.  Observation age, stale thresholds, and stale decisions belong to a
    future scheduler/control boundary and are deliberately absent.
    """

    state: QuadState
    timestamp: float
    validity: bool
    source: ObservationSource

    def __post_init__(self) -> None:
        if not isinstance(self.state, QuadState):
            raise TypeError("state must be a QuadState-compatible observation payload")
        if isinstance(self.timestamp, bool) or not isinstance(self.timestamp, (int, float)):
            raise TypeError("timestamp must be a real simulation-time value")
        timestamp = float(self.timestamp)
        if not isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if type(self.validity) is not bool:
            raise TypeError("validity must be a bool representing the whole observation")
        if not isinstance(self.source, ObservationSource):
            raise TypeError("source must be an explicit ObservationSource")
        object.__setattr__(self, "timestamp", timestamp)
