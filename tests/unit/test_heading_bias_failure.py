"""Calibration invalidation, irreversible rejection and explicit drift limitation."""

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ObservationProviderStatus
from estimation.navigation.filter import NavigationEstimateRejected
from navigation.heading_bias_application import admit, certificate_id, create_estimator
from navigation.heading_perturbation import MODEL, STEP_MODEL, HeadingPerturbation
from tests.unit.test_heading_bias_application import application, configuration, packet


def test_bias_change_preserves_old_stream_until_boundary_and_only_changes_heading():
    config = {"model": MODEL, "seed": 43, "std_rad": 0.001, "bias_rad": 0.003, "start_s": 0.0}
    old = HeadingPerturbation(config)
    new = HeadingPerturbation(
        {**config, "model": STEP_MODEL, "change_s": 1.0, "bias_change_rad": -0.05}
    )
    for t in (0.0, 0.05, 0.95, 1.0, 1.05):
        raw = packet(t)
        a, ra = old.apply(raw)
        b, rb = new.apply(raw)
        assert ra["noise_rad"] == rb["noise_rad"]
        assert b.imu is raw.imu and b.position is raw.position
        np.testing.assert_array_equal(b.delta_velocity_body_mps, raw.delta_velocity_body_mps)
        np.testing.assert_array_equal(b.delta_angle_body_rad, raw.delta_angle_body_rad)
        assert rb["bias_changed"] == (t >= 1.0)
        if t < 1.0:
            assert a.heading == b.heading
        else:
            assert b.heading.yaw_rad - a.heading.yaw_rad == pytest.approx(-0.05)


@pytest.mark.parametrize(
    "change", [{"change_s": 0.0}, {"change_s": True}, {"bias_change_rad": float("nan")}]
)
def test_invalid_bias_change_refused(change):
    config = {
        "model": STEP_MODEL,
        "seed": 1,
        "std_rad": 0.001,
        "bias_rad": 0.003,
        "start_s": 0.0,
        "change_s": 1.0,
        "bias_change_rad": 0.05,
        **change,
    }
    with pytest.raises(ValueError):
        HeadingPerturbation(config)


def test_incomplete_record_refuses_even_with_recomputed_integrity_digest():
    app = application()
    certificate = app["certificate"]
    certificate["record_complete"] = False
    certificate["certificate_id"] = certificate_id(
        {k: v for k, v in certificate.items() if k != "certificate_id"}
    )
    assert admit(app)["decision"] == "INFORMATION_REFUSED_KEEP_LEGACY"


@pytest.mark.parametrize("fault", ["step", "stale"])
def test_invalid_filter_cannot_resume_reinitialize_or_change_calibration(fault):
    app = application()
    estimator, _ = create_estimator(configuration(), app, gravity_mps2=9.80665)
    estimator.initialize(packet(), stationary_prior=True)
    frozen_mean, frozen_variance = estimator.bias_mean_rad, estimator.bias_variance_rad2
    for index in range(1, 41):
        estimator.update(packet(index * 0.005, aiding=index % 10 == 0))
    with pytest.raises(NavigationEstimateRejected):
        if fault == "step":
            estimator.update(packet(0.205, heading=0.053))
        else:
            for index in range(41, 72):
                estimator.update(replace(packet(index * 0.005), heading=None))
    assert estimator.status is ObservationProviderStatus.INVALID
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        estimator.update(packet(0.36))
    with pytest.raises(NavigationEstimateRejected, match="fresh estimator"):
        estimator.initialize(packet(), stationary_prior=True)
    assert estimator.status is ObservationProviderStatus.INVALID
    assert (estimator.bias_mean_rad, estimator.bias_variance_rad2) == (frozen_mean, frozen_variance)
    # Changing the caller's certificate cannot change an already initialized filter.
    app["certificate"]["mean_rad"] = -0.003
    assert estimator.bias_mean_rad == frozen_mean


def test_slow_drift_can_pass_nis_and_is_not_online_bias_tracking():
    estimator, _ = create_estimator(configuration(), application(), gravity_mps2=9.80665)
    estimator.initialize(packet(), stationary_prior=True)
    maximum_nis = 0.0
    for index in range(1, 4001):
        t = index * 0.005
        estimator.update(packet(t, heading=0.003 + 0.003 * t / 20.0, aiding=index % 10 == 0))
        if index % 10 == 0:
            maximum_nis = max(maximum_nis, estimator.innovation_records["heading"]["nis"])
    assert estimator.status is ObservationProviderStatus.READY
    assert maximum_nis < configuration()["heading_nis_limit"]
    assert estimator.bias_mean_rad == 0.003
    from core.state import euler_zyx_from_quaternion

    assert euler_zyx_from_quaternion(estimator.quaternion)[2] > 0.001
    assert np.isfinite(estimator.covariance).all()
