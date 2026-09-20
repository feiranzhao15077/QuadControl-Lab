"""Tests for the explicit observation-provider lifecycle contract."""

from __future__ import annotations

import numpy as np
import pytest

from core.contracts import (
    ImuMeasurement,
    ObservationProviderProtocol,
    ObservationProviderStatus,
)
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError

GRAVITY = 9.80665


def _measurement(time_s: float) -> ImuMeasurement:
    return ImuMeasurement(
        time_s=time_s,
        angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY]),
    )


def test_provider_lifecycle_requires_explicit_initialize_and_reset() -> None:
    provider = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)

    assert isinstance(provider, ObservationProviderProtocol)
    initial_status = provider.status
    assert initial_status is ObservationProviderStatus.UNINITIALIZED

    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        provider.update(_measurement(0.0))

    initialized = provider.initialize(_measurement(0.0))
    assert initialized is not None
    ready_status = provider.status
    assert ready_status is ObservationProviderStatus.READY

    updated = provider.update(_measurement(0.01))
    assert updated is not None

    provider.reset()
    reset_status = provider.status
    assert reset_status is ObservationProviderStatus.UNINITIALIZED

    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        provider.update(_measurement(0.02))


def test_provider_timestamp_comes_from_measurement() -> None:
    provider = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    first = _measurement(1.25)
    second = _measurement(1.50)

    initialized = provider.initialize(first)
    updated = provider.update(second)

    assert initialized is not None
    assert updated is not None
    assert initialized.timestamp == first.time_s
    assert updated.timestamp == second.time_s


def test_compatibility_time_argument_must_match_measurement() -> None:
    provider = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)

    with pytest.raises(EstimatorContractError, match=r"equal measurement\.time_s"):
        provider.initialize(_measurement(0.5), time_s=0.25)

    provider.initialize(_measurement(0.5))
    with pytest.raises(EstimatorContractError, match=r"equal measurement\.time_s"):
        provider.update(_measurement(0.6), time_s=0.55)
