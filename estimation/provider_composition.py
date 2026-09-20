"""Minimal observation-provider composition root.

This module assembles one explicit observation source for a run.  It does not create a
sensor, call a controller, advance simulation time, or implement an estimator algorithm.
The benchmark provider receives committed truth explicitly; the estimated provider
receives only an injected estimator and its ``ImuMeasurement`` input.
"""

from __future__ import annotations

from math import isfinite
from numbers import Real
from typing import TypeAlias

from core.contracts import (
    ControllerObservation,
    ImuMeasurement,
    ObservationProviderStatus,
    ObservationSource,
    ObservationValidity,
)
from core.state import QuadState
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorProtocol

__all__ = [
    "CompositionRoot",
    "EstimatedObservationProvider",
    "IdealBenchmarkObservationProvider",
    "ObservationCompositionRoot",
    "ObservationProviderFactory",
    "ProviderCompositionError",
]


class ProviderCompositionError(ValueError):
    """Raised when provider selection or lifecycle input violates the contract."""


def _validate_timestamp(time_s: float | None, *, required: bool) -> float:
    """Validate an explicitly supplied simulation timestamp."""
    if time_s is None:
        if required:
            raise ProviderCompositionError("time_s is required for the benchmark provider")
        raise ProviderCompositionError("time_s must not be omitted")
    if isinstance(time_s, bool) or not isinstance(time_s, Real):
        raise ProviderCompositionError("time_s must be a real simulation-time value")
    timestamp = float(time_s)
    if not isfinite(timestamp) or timestamp < 0.0:
        raise ProviderCompositionError("time_s must be finite and non-negative")
    return timestamp


def _validate_source(source: ObservationSource) -> ObservationSource:
    """Require an explicit source enum instead of silently coercing a string."""
    if not isinstance(source, ObservationSource):
        raise TypeError("source must be an explicit ObservationSource")
    if source is ObservationSource.TEST_FAKE:
        raise ProviderCompositionError("TEST_FAKE is not a production composition source")
    return source


def _validate_estimated_observation(
    observation: ControllerObservation,
) -> ControllerObservation:
    """Preserve estimated provenance and reject source rewriting or fallback."""
    if not isinstance(observation, ControllerObservation):
        raise ProviderCompositionError("estimator must return a ControllerObservation")
    if observation.source is not ObservationSource.ESTIMATED:
        raise ProviderCompositionError(
            "estimated provider received an observation with non-ESTIMATED source"
        )
    return observation


class IdealBenchmarkObservationProvider:
    """Explicit truth-backed provider for the benchmark-only observation path.

    The committed ``QuadState`` is an explicit input to this provider.  It is not
    discovered through a global, a simulation import, or a hidden truth accessor.  This
    provider is intentionally separate from the measurement-driven estimated path.
    """

    _SOURCE = ObservationSource.IDEAL_BENCHMARK

    def __init__(self) -> None:
        self._status = ObservationProviderStatus.UNINITIALIZED

    @property
    def source(self) -> ObservationSource:
        """Return the immutable source selected for this provider instance."""
        return self._SOURCE

    @property
    def status(self) -> ObservationProviderStatus:
        """Return the provider lifecycle status."""
        return self._status

    def initialize(
        self,
        state: QuadState,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Initialize from committed truth and an explicit simulation timestamp."""
        self._require_uninitialized("initialize")
        observation = self._make_observation(state, time_s)
        self._status = ObservationProviderStatus.READY
        return observation

    def update(
        self,
        state: QuadState,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Wrap the current committed truth without changing its numerical values."""
        if self._status is not ObservationProviderStatus.READY:
            raise ProviderCompositionError(
                "benchmark provider update requires explicit initialize()"
            )
        return self._make_observation(state, time_s)

    def reset(self) -> None:
        """Return this provider to the explicit uninitialized state."""
        self._status = ObservationProviderStatus.UNINITIALIZED

    @staticmethod
    def _make_observation(
        state: QuadState,
        time_s: float | None,
    ) -> ControllerObservation:
        if not isinstance(state, QuadState):
            raise ProviderCompositionError(
                "IDEAL_BENCHMARK provider requires an explicit QuadState input"
            )
        timestamp = _validate_timestamp(time_s, required=True)
        return ControllerObservation(
            state=state,
            timestamp=timestamp,
            validity=True,
            source=ObservationSource.IDEAL_BENCHMARK,
            field_validity=ObservationValidity.all_valid(),
        )

    def _require_uninitialized(self, operation: str) -> None:
        if self._status is not ObservationProviderStatus.UNINITIALIZED:
            raise ProviderCompositionError(
                f"{operation} requires UNINITIALIZED status; call reset() first"
            )


class EstimatedObservationProvider:
    """Provider glue around an injected estimator for the estimated path.

    The provider owns no sensor and constructs no estimator.  The composition root
    injects an :class:`EstimatorProtocol` implementation.  Returned observations are
    validated for ``ESTIMATED`` provenance and otherwise passed through unchanged,
    including partial or aggregate-invalid validity.
    """

    _SOURCE = ObservationSource.ESTIMATED

    def __init__(self, estimator: EstimatorProtocol) -> None:
        if not isinstance(estimator, EstimatorProtocol):
            raise TypeError("estimator must implement EstimatorProtocol")
        self._estimator = estimator

    @property
    def source(self) -> ObservationSource:
        """Return the immutable source selected for this provider instance."""
        return self._SOURCE

    @property
    def status(self) -> ObservationProviderStatus:
        """Expose the injected estimator's lifecycle without owning its state."""
        return self._estimator.status

    def initialize(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Explicitly initialize the injected estimator from one measurement."""
        return _validate_estimated_observation(self._estimator.initialize(measurement, time_s))

    def update(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        """Advance the injected estimator; failures are propagated without fallback."""
        return _validate_estimated_observation(self._estimator.update(measurement, time_s))

    def reset(self) -> None:
        """Reset only the injected estimator and its provider lifecycle."""
        self._estimator.reset()


ObservationProvider: TypeAlias = (
    IdealBenchmarkObservationProvider | EstimatedObservationProvider
)


class ObservationProviderFactory:
    """Create one source-specific provider from an explicit source enum."""

    @staticmethod
    def create_provider(
        source: ObservationSource,
        *,
        estimator: EstimatorProtocol | None = None,
    ) -> ObservationProvider:
        """Create a provider whose source cannot be changed after construction.

        The factory may construct the default estimator for the estimated path.  The
        provider itself receives that estimator by injection and never creates a sensor,
        controller, or fallback provider.
        """
        selected_source = _validate_source(source)
        if selected_source is ObservationSource.IDEAL_BENCHMARK:
            if estimator is not None:
                raise ProviderCompositionError(
                    "an estimator is not valid for the IDEAL_BENCHMARK path"
                )
            return IdealBenchmarkObservationProvider()

        selected_estimator = estimator or MinimalAttitudeEstimator()
        return EstimatedObservationProvider(selected_estimator)


class ObservationCompositionRoot:
    """Bind one immutable observation source and its provider for a run."""

    def __init__(
        self,
        source: ObservationSource,
        *,
        estimator: EstimatorProtocol | None = None,
    ) -> None:
        self._source = _validate_source(source)
        self._provider = ObservationProviderFactory.create_provider(
            self._source,
            estimator=estimator,
        )

    @property
    def source(self) -> ObservationSource:
        """Return the source selected at composition time."""
        return self._source

    def create_provider(self) -> ObservationProvider:
        """Return the already-bound provider; no runtime source switch is possible."""
        return self._provider


CompositionRoot = ObservationCompositionRoot
