"""Unit tests for the D-066 observation-provider and measurement contracts."""

from __future__ import annotations

from dataclasses import FrozenInstanceError

import numpy as np
import pytest

from core.contracts import (
    ControllerObservation,
    ImuMeasurement,
    ObservationProviderProtocol,
    ObservationProviderStatus,
    ObservationSource,
)
from core.state import stationary_state
from simulation.sensors import IdealImu
from simulation.sensors import ImuMeasurement as SensorImuMeasurement


class _FakeProvider:
    """Deterministic test double; it is not an estimator implementation."""

    def __init__(self) -> None:
        self._status = ObservationProviderStatus.UNINITIALIZED

    @property
    def status(self) -> ObservationProviderStatus:
        return self._status

    def initialize(
        self,
        measurement: str,
        time_s: float | None = None,
    ) -> ControllerObservation | None:
        if self._status is not ObservationProviderStatus.UNINITIALIZED:
            raise RuntimeError("initialize requires UNINITIALIZED status")
        if measurement == "not_ready":
            return None
        if time_s is None:
            raise ValueError("test provider requires an explicit timestamp")
        self._status = ObservationProviderStatus.READY
        return ControllerObservation(
            state=stationary_state(),
            timestamp=time_s,
            validity=True,
            source=ObservationSource.TEST_FAKE,
        )

    def update(self, measurement: str, time_s: float | None = None) -> ControllerObservation | None:
        if self._status is not ObservationProviderStatus.READY:
            return None
        if time_s is None:
            raise ValueError("test provider requires an explicit timestamp")
        if measurement == "not_ready":
            return None
        if measurement == "invalid":
            return ControllerObservation(
                state=stationary_state(),
                timestamp=time_s,
                validity=False,
                source=ObservationSource.TEST_FAKE,
            )
        self._status = ObservationProviderStatus.READY
        return ControllerObservation(
            state=stationary_state(),
            timestamp=time_s,
            validity=True,
            source=ObservationSource.TEST_FAKE,
        )

    def reset(self) -> None:
        self._status = ObservationProviderStatus.RESET
        self._status = ObservationProviderStatus.UNINITIALIZED


def test_fake_provider_structurally_satisfies_protocol() -> None:
    provider = _FakeProvider()

    assert isinstance(provider, ObservationProviderProtocol)


def test_provider_starts_uninitialized_and_does_not_fabricate_initial_observation() -> None:
    provider = _FakeProvider()

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    assert provider.initialize("not_ready", 0.0) is None
    assert provider.update("sample", 0.0) is None
    assert provider.status is ObservationProviderStatus.UNINITIALIZED


def test_provider_ready_update_propagates_timestamp_validity_and_source() -> None:
    provider = _FakeProvider()

    observation = provider.initialize("sample", 1.25)

    assert observation is not None
    assert observation.timestamp == 1.25
    assert observation.validity is True
    assert observation.source is ObservationSource.TEST_FAKE
    assert provider.status is ObservationProviderStatus.READY


def test_provider_invalid_update_is_explicit_and_never_falls_back_to_benchmark() -> None:
    provider = _FakeProvider()
    provider.initialize("sample", 1.0)

    observation = provider.update("invalid", 1.5)

    assert observation is not None
    assert observation.validity is False
    assert observation.source is ObservationSource.TEST_FAKE
    assert observation.source.value != ObservationSource.IDEAL_BENCHMARK.value
    assert provider.status is ObservationProviderStatus.READY


def test_reset_returns_provider_to_uninitialized_without_clock_or_truth_access() -> None:
    provider = _FakeProvider()
    provider.initialize("sample", 1.0)

    provider.reset()

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    assert ObservationProviderStatus.RESET.can_transition_to(
        ObservationProviderStatus.UNINITIALIZED
    )


def test_measurement_contract_is_shared_without_changing_imu_output() -> None:
    assert SensorImuMeasurement is ImuMeasurement

    measurement = IdealImu().sample(state=stationary_state(), time_s=0.25)

    assert isinstance(measurement, ImuMeasurement)
    assert measurement.time_s == 0.25


def test_measurement_contract_is_immutable() -> None:
    measurement = ImuMeasurement(
        time_s=0.0,
        angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.zeros(3),
    )

    with pytest.raises(FrozenInstanceError):
        measurement.time_s = 1.0  # type: ignore[misc]
    with pytest.raises(ValueError):
        measurement.angular_velocity_body_radps[0] = 1.0
