"""Estimator contracts shared by future estimation implementations."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from core.contracts import ControllerObservation, ImuMeasurement, ObservationProviderStatus

__all__ = ["EstimatorContractError", "EstimatorProtocol"]


class EstimatorContractError(ValueError):
    """Raised when an estimator lifecycle, measurement, or time contract is violated."""


@runtime_checkable
class EstimatorProtocol(Protocol):
    """Minimal explicit-lifecycle estimator contract.

    The measurement timestamp is the estimator's only time input. ``time_s`` is an
    optional compatibility argument for the D-066 provider boundary; when supplied it
    must equal ``measurement.time_s`` and is never used as an alternative time source.
    """

    @property
    def status(self) -> ObservationProviderStatus:
        """Return the estimator lifecycle status."""

    def initialize(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Explicitly initialize from one measurement."""

    def update(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Advance the estimate from one strictly newer measurement."""

    def reset(self) -> None:
        """Clear estimator state and return to ``UNINITIALIZED``."""
