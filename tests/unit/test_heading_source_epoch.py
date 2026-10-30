"""Per-fix epoch binding, metadata preservation and refusal before mutation."""

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ObservationProviderStatus
from core.contracts.navigation_measurement import HeadingFix
from estimation.navigation.filter import NavigationEstimateRejected
from navigation.heading_bias_application import BOUND_MODEL, create_estimator
from navigation.heading_perturbation import MODEL as NOISE_MODEL
from navigation.heading_perturbation import HeadingPerturbation
from navigation.heading_source import MODEL, SimulatedHeadingSource
from navigation.measurement_noise import WhiteMeasurementNoise
from tests.unit.test_heading_bias_application import application, configuration, packet


def bound_estimator():
    app = application()
    app["model"] = BOUND_MODEL
    return create_estimator(configuration(), app, gravity_mps2=9.80665)[0]


def measured(t=0.0, epoch="sensor-epoch"):
    raw = packet(t)
    return replace(raw, heading=replace(raw.heading, sensor_epoch=epoch))


@pytest.mark.parametrize("epoch", ["", " ", 17, False])
def test_invalid_metadata_cannot_form_a_heading_fix(epoch):
    with pytest.raises(ValueError, match="epoch"):
        HeadingFix(0.0, 0.0, sensor_epoch=epoch)


def test_source_and_noise_preserve_numeric_sensor_fields_and_epoch():
    source = SimulatedHeadingSource(
        {
            "model": MODEL,
            "initial_epoch": "sensor-epoch",
            "changes": [{"time_s": 1.0, "epoch": "replacement"}],
        }
    )
    fix, record = source.apply(HeadingFix(0.0, 0.1))
    assert fix.yaw_rad == 0.1 and fix.sensor_epoch == record["sensor_epoch"] == "sensor-epoch"
    fix, record = source.apply(HeadingFix(1.0, 0.1))
    assert fix.yaw_rad == 0.1 and fix.sensor_epoch == record["sensor_epoch"] == "replacement"
    with pytest.raises(ValueError, match="increasing"):
        source.apply(HeadingFix(1.0, 0.1))
    raw = measured()
    noisy, _ = WhiteMeasurementNoise(
        {
            "model": "INDEPENDENT_GAUSSIAN_WHITE_V1",
            "seed": 1,
            "position_std_m": 0.005,
            "accel_density": 0.001,
            "gyro_density": 0.00005,
        },
        0.005,
    ).apply(raw)
    noisy, _ = HeadingPerturbation(
        {"model": NOISE_MODEL, "seed": 2, "std_rad": 0.001, "bias_rad": 0.003, "start_s": 0.0}
    ).apply(noisy)
    assert noisy.heading.sensor_epoch == "sensor-epoch"


@pytest.mark.parametrize("epoch", [None, "replacement"])
def test_initial_epoch_refusal_latches_invalid_before_any_initialization(epoch):
    estimator = bound_estimator()
    before = estimator.covariance.copy()
    with pytest.raises(NavigationEstimateRejected, match="epoch"):
        estimator.initialize(measured(epoch=epoch), stationary_prior=True)
    assert estimator.status is ObservationProviderStatus.INVALID
    assert estimator.previous_imu is None
    np.testing.assert_array_equal(estimator.covariance, before)
    with pytest.raises(NavigationEstimateRejected, match="fresh estimator"):
        estimator.initialize(measured(), stationary_prior=True)


@pytest.mark.parametrize("epoch", [None, "replacement"])
def test_runtime_epoch_refusal_precedes_propagation_and_position_heading_correction(epoch):
    estimator = bound_estimator()
    estimator.initialize(measured(), stationary_prior=True)
    for index in range(1, 11):
        estimator.update(measured(index * 0.005))
    position, velocity = estimator.position.copy(), estimator.velocity.copy()
    quaternion, covariance = estimator.quaternion.copy(), estimator.covariance.copy()
    heading_time, position_time = estimator.heading_time, estimator.position_time
    previous_imu = estimator.previous_imu
    with pytest.raises(NavigationEstimateRejected, match="epoch"):
        estimator.update(measured(0.055, epoch=epoch))
    assert estimator.status is ObservationProviderStatus.INVALID
    for current, before in (
        (estimator.position, position),
        (estimator.velocity, velocity),
        (estimator.quaternion, quaternion),
        (estimator.covariance, covariance),
    ):
        np.testing.assert_array_equal(current, before)
    assert (estimator.heading_time, estimator.position_time) == (heading_time, position_time)
    assert estimator.previous_imu is previous_imu
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        estimator.update(measured(0.06))
    with pytest.raises(NavigationEstimateRejected, match="hot reset"):
        estimator.reset()


def test_bound_mode_refuses_inactive_prior_instead_of_silent_legacy_downgrade():
    app = application(0.0)
    app["model"] = BOUND_MODEL
    with pytest.raises(ValueError, match="active signed prior"):
        create_estimator(configuration(), app, gravity_mps2=9.80665)


@pytest.mark.parametrize(
    "change",
    [
        {"initial_epoch": ""},
        {"changes": [{"time_s": 0.0, "epoch": "next"}]},
        {"changes": [{"time_s": float("nan"), "epoch": "next"}]},
        {"changes": [{"time_s": 1.0, "epoch": ""}]},
    ],
)
def test_invalid_source_schedules_refused(change):
    with pytest.raises(ValueError):
        SimulatedHeadingSource({"model": MODEL, "initial_epoch": "epoch", "changes": [], **change})
