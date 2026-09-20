"""Adapter from D-064 observations to the existing controller state input.

The existing ``ControllerPipeline`` consumes a :class:`core.state.QuadState`.  This module
adapts a valid :class:`ControllerObservation` to that input without changing the pipeline
and without discarding the observation's provenance.

Invalid-observation behaviour is deliberately unresolved.  An invalid observation yields
an explicit result with ``controller_state=None``; the adapter does not substitute truth,
reuse a previous state, drop the event, stop a simulation, or call a controller.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from core.contracts.observation import (
    ControllerObservation,
    ObservationSource,
    ObservationValidity,
)
from core.state import QuadState

__all__ = ["ObservationAdapter", "ObservationAdapterResult"]


@dataclass(frozen=True, slots=True)
class ObservationAdapterResult:
    """Explicit result of adapting one controller observation.

    ``controller_state`` is the exact state input expected by ``ControllerPipeline`` only
    when aggregate and field-level validity are both complete. It is ``None`` for a
    partial or invalid observation, which prevents an incomplete state from crossing the
    controller boundary. Source, timestamp, aggregate validity, and field validity are
    retained for logging and future boundary decisions; no field is filled by this class.
    """

    controller_state: QuadState | None
    timestamp: float
    validity: bool
    source: ObservationSource
    field_validity: ObservationValidity | None = None

    def __post_init__(self) -> None:
        if isinstance(self.timestamp, bool) or not isinstance(self.timestamp, (int, float)):
            raise TypeError("timestamp must be a real simulation-time value")
        timestamp = float(self.timestamp)
        if not isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if type(self.validity) is not bool:
            raise TypeError(
                "validity must be a bool representing whole observation aggregate validity"
            )
        if not isinstance(self.source, ObservationSource):
            raise TypeError("source must be an ObservationSource")
        if self.field_validity is None:
            field_validity = (
                ObservationValidity.all_valid()
                if self.validity
                else ObservationValidity.all_invalid()
            )
        elif not isinstance(self.field_validity, ObservationValidity):
            raise TypeError("field_validity must be an ObservationValidity")
        else:
            field_validity = self.field_validity
        if self.validity != field_validity.is_complete:
            raise ValueError(
                "validity must equal field_validity.is_complete; partial results "
                "must use validity=False"
            )
        if self.validity and self.controller_state is None:
            raise ValueError("a valid adapter result requires controller_state")
        if not self.validity and self.controller_state is not None:
            raise ValueError(
                "an invalid or incomplete adapter result cannot expose controller_state"
            )
        if self.controller_state is not None and not isinstance(self.controller_state, QuadState):
            raise TypeError("controller_state must be a QuadState or None")
        object.__setattr__(self, "timestamp", timestamp)
        object.__setattr__(self, "field_validity", field_validity)

    @property
    def ready(self) -> bool:
        """Whether the result contains a state that may be passed to the pipeline."""
        return self.validity and self.field_validity is not None and self.field_validity.is_complete


class ObservationAdapter:
    """Stateless conversion boundary; owns no estimator, sensor, truth, or policy."""

    @staticmethod
    def adapt(observation: ControllerObservation) -> ObservationAdapterResult:
        """Preserve metadata and expose state only for a valid observation."""
        if not isinstance(observation, ControllerObservation):
            raise TypeError("observation must be a ControllerObservation")
        return ObservationAdapterResult(
            controller_state=observation.state if observation.validity else None,
            timestamp=observation.timestamp,
            validity=observation.validity,
            source=observation.source,
            field_validity=observation.field_validity,
        )
