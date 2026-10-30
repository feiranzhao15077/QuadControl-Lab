"""Admission, common-error covariance and fail-closed calibrated fusion."""

import copy
import json
from pathlib import Path

import numpy as np
import pytest

from core.contracts import ObservationProviderStatus
from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.state import euler_zyx_from_quaternion
from estimation.navigation.filter import AidedInertialEstimator, NavigationEstimateRejected
from estimation.navigation.heading_consider import HeadingConsiderEstimator
from navigation.covariance_matching import matched_estimator
from navigation.heading_bias_application import MODEL, admit, create_estimator, make_certificate

ROOT = Path(__file__).resolve().parents[2]


def application(mean=0.003, **changes):
    fit = {
        "status": "SUFFICIENT_LOCAL_INFORMATION",
        "end_s": 798.8,
        "bias_rad": mean,
        "local_std_rad": 0.0005,
        "total_linearization_correction_rad": 0.004,
        **changes,
    }
    certificate = make_certificate(
        fit,
        complete=True,
        trace_sha256="a" * 64,
        sensor_epoch="sensor-epoch",
        calibration_session="calibration",
    )
    return {
        "model": MODEL,
        "certificate": certificate,
        "sensor_epoch": "sensor-epoch",
        "application_session": "fresh-flight",
        "initialization": "INDEPENDENT_STATIONARY_RECORD",
    }


def configuration():
    base = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
        "estimator"
    ]
    cfg = matched_estimator(
        base, {"position_std_m": 0.005, "accel_density": 0.001, "gyro_density": 0.00005}
    )
    cfg.update(
        position_rejection_policy="BOUNDED_SINGLE_POSITION_REJECTION_V1",
        initial_position_budget_m=0.05,
    )
    return cfg


def packet(t=0.0, heading=0.003, force=(0.0, 0.0, 9.80665), aiding=True):
    return NavigationMeasurements(
        ImuMeasurement(
            time_s=t,
            angular_velocity_body_radps=np.zeros(3),
            specific_force_body_mps2=np.array(force),
        ),
        PositionFix(t, np.array([0.0, 0.0, 2.5])) if aiding else None,
        HeadingFix(t, heading) if aiding else None,
        integrated_dt_s=0.005 if t else 0.0,
        delta_velocity_body_mps=np.array(force) * 0.005 if t else None,
        delta_angle_body_rad=np.zeros(3) if t else None,
    )


@pytest.mark.parametrize("mean", [-0.003, 0.003])
def test_signed_admission_and_sensor_only_initialization(mean):
    app = application(mean)
    estimator, report = create_estimator(configuration(), app, gravity_mps2=9.80665)
    raw = packet(heading=mean)
    estimator.initialize(raw, stationary_prior=True)
    assert isinstance(estimator, HeadingConsiderEstimator) and report["active"]
    assert abs(euler_zyx_from_quaternion(estimator.quaternion)[2]) < 1e-12
    assert raw.heading.yaw_rad == mean
    assert estimator.covariance.shape == (10, 10)


@pytest.mark.parametrize(
    "changes,decision",
    [
        ({"bias_rad": 0.0}, "ZERO_COMPATIBLE_KEEP_LEGACY"),
        ({"local_std_rad": 0.01}, "INFORMATION_REFUSED_KEEP_LEGACY"),
        ({"end_s": 10.0}, "INFORMATION_REFUSED_KEEP_LEGACY"),
    ],
)
def test_zero_and_insufficient_information_select_exact_legacy_class(changes, decision):
    app = application(**changes)
    estimator, report = create_estimator(configuration(), app, gravity_mps2=9.80665)
    assert type(estimator) is AidedInertialEstimator
    assert report["decision"] == decision and not report["active"]


def test_same_record_wrong_epoch_and_tampering_refused():
    app = application()
    app["application_session"] = "calibration"
    with pytest.raises(ValueError, match="Same-record"):
        admit(app)
    app = application()
    app["sensor_epoch"] = "another-sensor"
    with pytest.raises(ValueError, match="epoch"):
        admit(app)
    app = application()
    app["certificate"]["mean_rad"] = -0.003
    with pytest.raises(ValueError, match="digest"):
        admit(app)


def test_certificate_ignores_audit_truth_fields():
    fit = {
        "status": "SUFFICIENT_LOCAL_INFORMATION",
        "end_s": 798.8,
        "bias_rad": 0.003,
        "local_std_rad": 0.0005,
        "total_linearization_correction_rad": 0.003,
    }
    kwargs = {
        "complete": True,
        "trace_sha256": "a" * 64,
        "sensor_epoch": "epoch",
        "calibration_session": "cal",
    }
    a = make_certificate(fit, **kwargs)
    fit.update(
        audit_only_injected_bias_rad="POISON", truth_state="POISON", expected_decision="POISON"
    )
    assert a == make_certificate(fit, **kwargs)


def test_repeated_heading_cannot_average_away_common_calibration_error():
    estimator, _ = create_estimator(configuration(), application(), gravity_mps2=9.80665)
    estimator.initialize(packet(), stationary_prior=True)
    shared = estimator.bias_variance_rad2
    h = np.zeros((1, 10))
    h[0, 8:10] = 1.0
    for _ in range(1000):
        estimator._correct(np.array([0.0]), h, 0.002**2, 10.83, kind="heading")
    assert estimator.covariance[8, 8] >= shared - 1e-18
    assert estimator.covariance[9, 9] == pytest.approx(shared, abs=1e-18)
    assert estimator.covariance[8, 9] == pytest.approx(-shared, abs=1e-18)
    assert np.linalg.eigvalsh(estimator.covariance).min() >= -1e-15


def test_full_propagation_keeps_shared_variance_and_original_rejection():
    estimator, _ = create_estimator(configuration(), application(), gravity_mps2=9.80665)
    estimator.initialize(packet(), stationary_prior=True)
    variance = estimator.bias_variance_rad2
    for index in range(1, 201):
        estimator.update(packet(index * 0.005, aiding=index % 10 == 0))
    assert estimator.covariance[9, 9] == pytest.approx(variance, abs=1e-18)
    with pytest.raises(NavigationEstimateRejected, match="NIS"):
        estimator.update(packet(1.005, heading=0.053))
    assert estimator.status is ObservationProviderStatus.INVALID


def test_tilted_initialization_has_correct_bias_cross_covariance_and_no_hot_reset():
    estimator, _ = create_estimator(configuration(), application(), gravity_mps2=9.80665)
    estimator.initialize(packet(force=(0.01, -0.02, 9.80665)), stationary_prior=True)
    from core.state import rotation_from_quaternion

    direction = rotation_from_quaternion(estimator.quaternion).T @ np.array([0.0, 0.0, 1.0])
    np.testing.assert_allclose(
        estimator.covariance[6:9, 9], -direction * estimator.bias_variance_rad2, atol=1e-18
    )
    with pytest.raises(NavigationEstimateRejected, match="hot reset"):
        estimator.reset()


def test_unsupported_delay_combination_refused():
    cfg = copy.deepcopy(configuration())
    cfg["delayed_position_fusion"] = {"unsupported": True}
    with pytest.raises(ValueError, match="delayed"):
        create_estimator(cfg, application(), gravity_mps2=9.80665)
