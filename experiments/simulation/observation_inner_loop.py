"""Observation-only experiment assembly for the estimated attitude inner-loop path.

This module is deliberately smaller than :mod:`simulation.runner.closed_loop`.  It
connects one explicit observation source to the already-frozen
``ControllerPipeline`` call boundary, but it does not advance a plant, call a mixer,
or own a simulation clock.

The two supported paths are bound at construction and cannot be switched at runtime:

``IDEAL_BENCHMARK``
    committed ``QuadState`` -> benchmark provider -> consumer adapter -> controller

``ESTIMATED``
    truth -> ``IdealImu`` -> ``MinimalAttitudeEstimator`` -> estimated provider ->
    consumer adapter -> controller

The truth input in the second path is used only at the sensor boundary.  The
estimator and provider receive an ``ImuMeasurement`` and never receive the truth
state.  The returned state view preserves the partial-observation metadata, so a
consumer-specific acceptance does not reclassify it as a full-state estimate.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from controllers import ControllerPipeline, ControlStep
from controllers.reference import AllocationFeedback, AttitudeReference
from core.contracts import (
    ConsumerObservationAdapter,
    ConsumerObservationAdapterResult,
    ConsumerObservationProfile,
    ControllerObservation,
    ObservationProviderStatus,
    ObservationSource,
)
from core.state import QuadState
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorProtocol
from estimation.provider_composition import (
    EstimatedObservationProvider,
    IdealBenchmarkObservationProvider,
    ObservationCompositionRoot,
)
from simulation.sensors import IdealImu, SensorModelProtocol

__all__ = [
    "AttitudeInnerLoopObservationPath",
    "InnerLoopObservationStep",
    "ObservationPathError",
]


class ObservationPathError(RuntimeError):
    """An observation path could not provide the inner-loop input."""


@dataclass(frozen=True, slots=True)
class InnerLoopObservationStep:
    """One observation-to-controller update, without plant-side effects."""

    observation: ControllerObservation
    adapted: ConsumerObservationAdapterResult
    control_step: ControlStep


class AttitudeInnerLoopObservationPath:
    """Bind one observation source to the existing attitude/rate pipeline.

    This is an assembly boundary, not a controller replacement.  The injected
    ``ControllerPipeline`` remains unchanged and receives the ``QuadState`` carrier
    from :class:`ConsumerObservationAdapter`.  ``source`` is immutable for the life
    of an instance; selecting a different path requires constructing a new instance.
    """

    def __init__(
        self,
        *,
        source: ObservationSource,
        controller: ControllerPipeline,
        attitude_reference: AttitudeReference,
        collective_thrust_N: float,
        dt_control_s: float,
        random_seed: int = 0,
        sensor: SensorModelProtocol | None = None,
        estimator: EstimatorProtocol | None = None,
    ) -> None:
        if source not in (
            ObservationSource.IDEAL_BENCHMARK,
            ObservationSource.ESTIMATED,
        ):
            raise ValueError(
                "attitude inner-loop path supports only IDEAL_BENCHMARK or ESTIMATED"
            )
        if not isinstance(controller, ControllerPipeline):
            raise TypeError("controller must be a ControllerPipeline")
        if not isinstance(attitude_reference, AttitudeReference):
            raise TypeError("attitude_reference must be an AttitudeReference")
        if isinstance(collective_thrust_N, bool) or not isfinite(collective_thrust_N):
            raise ValueError("collective_thrust_N must be finite")
        if collective_thrust_N < 0.0:
            raise ValueError("collective_thrust_N must be non-negative")
        if isinstance(dt_control_s, bool) or not isfinite(dt_control_s):
            raise ValueError("dt_control_s must be finite")
        if dt_control_s <= 0.0:
            raise ValueError("dt_control_s must be positive")
        if type(random_seed) is not int:
            raise TypeError("random_seed must be an int")
        if source is ObservationSource.IDEAL_BENCHMARK and (
            sensor is not None or estimator is not None
        ):
            raise ValueError(
                "IDEAL_BENCHMARK does not accept sensor or estimator dependencies"
            )

        self._source = source
        self._controller = controller
        self._reference = attitude_reference
        self._collective_thrust_N = float(collective_thrust_N)
        self._dt_control_s = float(dt_control_s)
        self._last_timestamp_s: float | None = None
        self._sensor: SensorModelProtocol | None = None
        self._estimated_provider: EstimatedObservationProvider | None = None
        self._benchmark_provider: IdealBenchmarkObservationProvider | None = None

        if source is ObservationSource.IDEAL_BENCHMARK:
            provider = ObservationCompositionRoot(source).create_provider()
            if not isinstance(provider, IdealBenchmarkObservationProvider):
                raise ObservationPathError(
                    "IDEAL_BENCHMARK composition did not create a benchmark provider"
                )
            self._benchmark_provider = provider
        else:
            self._sensor = sensor if sensor is not None else IdealImu(random_seed=random_seed)
            selected_estimator = (
                estimator if estimator is not None else MinimalAttitudeEstimator()
            )
            provider = ObservationCompositionRoot(
                source,
                estimator=selected_estimator,
            ).create_provider()
            if not isinstance(provider, EstimatedObservationProvider):
                raise ObservationPathError(
                    "ESTIMATED composition did not create an estimated provider"
                )
            self._estimated_provider = provider

    @property
    def source(self) -> ObservationSource:
        """The immutable observation source selected at construction."""
        return self._source

    @property
    def provider_status(self) -> ObservationProviderStatus:
        """Expose provider lifecycle for integration logs and tests."""
        if self._source is ObservationSource.IDEAL_BENCHMARK:
            assert self._benchmark_provider is not None
            return ObservationProviderStatus.READY
        assert self._estimated_provider is not None
        return self._estimated_provider.status

    @property
    def last_timestamp_s(self) -> float | None:
        """Return the last committed observation timestamp, if one exists."""
        return self._last_timestamp_s

    def step(
        self,
        *,
        state: QuadState,
        time_s: float,
        feedback: AllocationFeedback | None = None,
    ) -> InnerLoopObservationStep:
        """Produce one attitude/rate control update from the selected path.

        ``state`` is passed to ``IdealImu`` only for the ``ESTIMATED`` path.  It is
        never passed to the estimator, provider, or adapter.  For the benchmark path
        it is the explicit truth input to the benchmark provider by design.
        """
        if not isinstance(state, QuadState):
            raise TypeError("state must be a QuadState")
        timestamp = self._validate_time(time_s)
        if self._last_timestamp_s is not None and timestamp <= self._last_timestamp_s:
            raise ObservationPathError(
                "observation path timestamps must be strictly increasing"
            )

        observation = self._observe(state, timestamp)
        adapted = ConsumerObservationAdapter.adapt(
            observation,
            ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
        )
        if not adapted.accepted or adapted.state_view is None:
            raise ObservationPathError(
                adapted.rejection_reason or "attitude inner-loop observation rejected"
            )
        if self._source is ObservationSource.ESTIMATED and adapted.state_view.state is state:
            raise ObservationPathError(
                "ESTIMATED observation path returned the truth state object"
            )

        control_step = self._controller.step(
            state=adapted.state_view.state,
            reference=self._reference,
            total_thrust_N=self._collective_thrust_N,
            dt_control_s=self._dt_control_s,
            feedback=feedback,
        )
        self._last_timestamp_s = timestamp
        return InnerLoopObservationStep(
            observation=observation,
            adapted=adapted,
            control_step=control_step,
        )

    def _observe(self, state: QuadState, timestamp: float) -> ControllerObservation:
        if self._source is ObservationSource.IDEAL_BENCHMARK:
            provider = self._benchmark_provider
            assert provider is not None
            if provider.status is ObservationProviderStatus.UNINITIALIZED:
                return provider.initialize(state, timestamp)
            return provider.update(state, timestamp)

        sensor = self._sensor
        estimated_provider = self._estimated_provider
        assert sensor is not None and estimated_provider is not None
        measurement = sensor.sample(state=state, time_s=timestamp)
        if estimated_provider.status is ObservationProviderStatus.UNINITIALIZED:
            return estimated_provider.initialize(measurement)
        return estimated_provider.update(measurement)

    @staticmethod
    def _validate_time(time_s: float) -> float:
        if isinstance(time_s, bool) or not isinstance(time_s, (int, float)):
            raise TypeError("time_s must be a real simulation-time value")
        timestamp = float(time_s)
        if not isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("time_s must be finite and non-negative")
        return timestamp
