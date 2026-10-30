"""Causal rolling observer, source health, exception isolation and numeric invariance."""

import copy
import io
import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from core.contracts.navigation_measurement import HeadingFix
from navigation.heading_perturbation import MODEL as FIXED_MODEL
from navigation.heading_perturbation import RAMP_MODEL, HeadingPerturbation
from navigation.heading_reference_sensor import MODEL as SENSOR_MODEL
from navigation.heading_reference_sensor import HeadingReference
from navigation.heading_shadow import MODEL, validate_shadow
from navigation.sensing import EstimatedNavigationStream
from tests.unit.test_heading_bias_application import ROOT, packet


def settings():
    cfg = json.loads((ROOT / "configs/autonomy/heading_gyro_constraint_v1.json").read_text())
    return {
        "sensor": {
            "model": SENSOR_MODEL,
            "seed": 20261030512,
            "period_s": 0.2,
            "std_rad": 0.001,
            "constant_offset_rad": 0.001,
            "bias_rate_radps": 0.0,
            "sensor_epoch": "reference",
            "fault": None,
        },
        "monitor": {
            "model": MODEL,
            "primary_epoch": "primary",
            "reference_epoch": "reference",
            "window_s": 20.0,
            "evaluation_period_s": 5.0,
            "maximum_reference_age_s": 0.25,
            "imu_period_s": 0.005,
            "calibration": {**cfg["calibration"], "reference_std_rad": 0.001},
            "decision": cfg["decision"],
        },
    }


def raw(t, rate=0.0):
    p = packet(t, heading=0.003 + rate * t, aiding=round(t / 0.005) % 10 == 0)
    return replace(p, heading=replace(p.heading, sensor_epoch="primary")) if p.heading else p


@pytest.mark.parametrize(
    "primary,reference,expected",
    [
        (0.0, 0.0, "NO_CHANGE_EVIDENCE"),
        (0.00015, 0.0, "HEADING_DISAGREEMENT"),
        (0.0, 0.00015, "HEADING_DISAGREEMENT"),
        (0.00015, 0.00015, "NO_CHANGE_EVIDENCE"),
    ],
)
def test_causal_two_windows_detect_relative_change_and_common_drift_limitation(
    primary, reference, expected
):
    config = settings()
    config["sensor"]["bias_rate_radps"] = reference
    sensor, monitor = validate_shadow(config)
    events = []
    for index in range(5001):
        t = index * 0.005
        measured = raw(t, primary)
        fix, _ = sensor.sample(t, 0.0)
        event = monitor.observe(measured, fix)
        if event is not None:
            events.append(event)
        if t < 20:
            assert not monitor.available
    assert [r["time_s"] for r in events] == [0.0, 20.0, 25.0]
    assert [r.get("window_start_s") for r in events[1:]] == [0.0, 5.0]
    assert all(r["status"] == expected for r in events[1:])
    assert monitor.report()["maximum_buffered_samples"] == 4001
    assert monitor.report()["evaluations"] == 2
    assert measured.heading.yaw_rad == 0.003 + primary * 25.0


@pytest.mark.parametrize(
    "fault,status,time",
    [
        ("DROPOUT", "UNAVAILABLE_REFERENCE_AGE", 0.455),
        ("STALE", "UNAVAILABLE_REFERENCE_TIMESTAMP", 0.4),
        ("EPOCH_CHANGE", "UNAVAILABLE_REFERENCE_SOURCE", 0.4),
    ],
)
def test_reference_fault_latches_unavailable_without_future_fusion(fault, status, time):
    config = settings()
    config["sensor"]["fault"] = {"kind": fault, "start_s": 0.4}
    sensor, monitor = validate_shadow(config)
    last = None
    for index in range(121):
        t = index * 0.005
        fix, _ = sensor.sample(t, 0.0)
        event = monitor.observe(raw(t), fix)
        if event is not None:
            last = event
    assert last["status"] == status and last["time_s"] == pytest.approx(time)
    assert monitor.latched and not monitor.available and monitor.evaluations == 0
    assert monitor.observe(raw(0.605), HeadingReference(0.605, 0.0, "reference")) is None
    assert monitor.report()["status"] == status


def test_ramp_preserves_old_rng_values_and_source_metadata():
    cfg = {"model": FIXED_MODEL, "seed": 4, "std_rad": 0.001, "bias_rad": 0.003, "start_s": 0.0}
    old = HeadingPerturbation(cfg)
    new = HeadingPerturbation({**cfg, "model": RAMP_MODEL, "bias_rate_radps": 0.00015})
    for t in (0.0, 0.05, 0.1):
        p = raw(t)
        a, ra = old.apply(p)
        b, rb = new.apply(p)
        assert ra["noise_rad"] == rb["noise_rad"]
        assert b.heading.sensor_epoch == "primary"
        assert b.heading.yaw_rad - a.heading.yaw_rad == pytest.approx(0.00015 * t)
        np.testing.assert_array_equal(b.delta_velocity_body_mps, p.delta_velocity_body_mps)


@pytest.mark.parametrize("broken_log", [False, True])
def test_stream_observer_failure_is_reported_without_primary_exception_or_mutation(broken_log):
    stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
    _, stream.heading_shadow = validate_shadow(settings())

    class BrokenSensor:
        def sample(self, *args):
            raise RuntimeError("isolated shadow error")

    class BrokenLog(io.StringIO):
        def write(self, *args):
            raise OSError("shadow log unavailable")

    stream.shadow_sensor = BrokenSensor()
    stream.shadow_trace = BrokenLog() if broken_log else io.StringIO()
    stream.reference_trace = io.StringIO()
    sentinel = object()
    stream.filter = sentinel
    p = raw(0.0)
    original = p.imu.specific_force_body_mps2.copy()
    context = SimpleNamespace(
        time_s=0.0, state=SimpleNamespace(attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]))
    )
    stream._observe_heading_shadow(p, context)
    assert stream.filter is sentinel
    np.testing.assert_array_equal(p.imu.specific_force_body_mps2, original)
    assert stream.heading_shadow.report()["status"] == "UNAVAILABLE_PROCESSING_ERROR"


def test_monitor_rejects_raw_source_and_has_no_implicit_health_on_warmup():
    _, monitor = validate_shadow(settings())
    p = raw(0.0)
    p = replace(p, heading=HeadingFix(0.0, 0.003, sensor_epoch="changed"))
    event = monitor.observe(p, HeadingReference(0.0, 0.0, "reference"))
    assert event["status"] == "UNAVAILABLE_PRIMARY_SOURCE" and not event["available"]


def test_invalid_setup_and_mutation_of_callers_config():
    cfg = settings()
    _, monitor = validate_shadow(cfg)
    cfg["monitor"]["primary_epoch"] = "altered"
    assert monitor.config["primary_epoch"] == "primary"
    bad = copy.deepcopy(settings())
    bad["sensor"]["std_rad"] = 0.002
    with pytest.raises(ValueError, match="variance"):
        validate_shadow(bad)
    bad = settings()
    bad["monitor"]["reference_epoch"] = "primary"
    with pytest.raises(ValueError, match="distinct"):
        validate_shadow(bad)
