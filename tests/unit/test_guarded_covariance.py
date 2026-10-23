"""Bounded rejection must equal a missing correction, never a hidden good fix."""

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ObservationProviderStatus
from core.contracts.navigation_measurement import PositionFix
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected
from navigation.covariance_matching import matched_estimator
from tests.unit.test_aided_inertial_navigation import packet
from tests.unit.test_covariance_matching import BASE, PROFILES


def initialized(profile="medium"):
    config = matched_estimator(BASE, PROFILES[profile])
    config.update(
        position_rejection_policy="BOUNDED_SINGLE_POSITION_REJECTION_V1",
        initial_position_budget_m=0.05,
    )
    e = AidedInertialEstimator(config)
    e.initialize(packet(0.0, [0.0, 0.0, 0.0], 0.0), stationary_prior=True)
    return e


def test_single_rejected_fix_equals_imu_prediction_with_no_position_measurement():
    rejected, missing = initialized(), initialized()
    observation = rejected.update(packet(0.005, [0.04, 0, 0], 0.0))
    expected = missing.update(packet(0.005, None, 0.0))
    assert rejected.innovation_records["position"]["accepted"] is False
    assert rejected.innovation_records["position"]["decision"] == "PREDICTION_ONLY"
    assert 16.27 < rejected.last_position_nis <= 65.08
    np.testing.assert_array_equal(observation.state.as_vector(), expected.state.as_vector())
    np.testing.assert_array_equal(rejected.covariance, missing.covariance)
    assert rejected.position_time == 0.0 and rejected.position_received_time == 0.005
    assert rejected.status is ObservationProviderStatus.READY
    rejected.update(packet(0.01, [0.0, 0.0, 0.0], 0.0))
    assert rejected.position_time == 0.01 and rejected.consecutive_position_rejections == 0


@pytest.mark.parametrize("jump", [0.04, 1.0])
def test_persistent_or_severe_position_fault_latches_invalid(jump):
    e = initialized()
    if jump < 1:
        e.update(packet(0.005, [jump, 0, 0], 0.0))
    with pytest.raises(NavigationEstimateRejected, match="innovation"):
        e.update(packet(0.01 if jump < 1 else 0.005, [jump, 0, 0], 0.0))
    assert e.status is ObservationProviderStatus.INVALID
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        e.update(packet(0.015))


def test_heading_fault_is_immediately_fatal():
    e = initialized()
    with pytest.raises(NavigationEstimateRejected, match="innovation"):
        e.update(packet(0.005, None, 0.5))


def test_rejected_position_does_not_renew_aiding_age():
    e = initialized()
    for i in range(1, 30):
        e.update(packet(i * 0.005, None, 0.0))
    # Moderate outlier at .15s is rejected but cannot renew time of last good fix.
    e.update(packet(0.15, [0.04, 0, 0], 0.0))
    assert e.position_time == 0.0
    with pytest.raises(NavigationEstimateRejected, match="aiding is stale"):
        e.update(packet(0.155, None, 0.0))


def test_repeated_rejected_fix_timestamp_is_still_fatal():
    e = initialized()
    e.update(packet(0.005, [0.04, 0, 0], 0.0))
    with pytest.raises(NavigationEstimateRejected, match="stale or repeated"):
        e.update(replace(packet(0.01), position=PositionFix(0.005, np.zeros(3))))


@pytest.mark.parametrize("profile", ["high", "gps_scale"])
def test_initial_sensor_precision_refuses_even_a_lucky_exact_fix(profile):
    with pytest.raises(NavigationEstimateRejected, match="LOCALIZATION_PRECISION_INSUFFICIENT"):
        initialized(profile)


@pytest.mark.parametrize("profile", ["low", "medium"])
def test_admitted_profiles_keep_original_nis_and_age_limits(profile):
    e = initialized(profile)
    assert e.config["position_nis_limit"] == 16.27
    assert e.config["heading_nis_limit"] == 10.83
    assert e.config["maximum_aiding_age_s"] == 0.15


def test_bad_policy_cannot_silently_enable_recovery():
    with pytest.raises(ValueError, match="Unknown position rejection"):
        AidedInertialEstimator({**BASE, "position_rejection_policy": "anything"})
    with pytest.raises(ValueError, match="requires matched"):
        AidedInertialEstimator({**BASE, "position_rejection_policy": "BOUNDED_SINGLE_POSITION_REJECTION_V1"})
