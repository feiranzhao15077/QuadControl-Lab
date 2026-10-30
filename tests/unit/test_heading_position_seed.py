"""Independent proper-rotation geometry, refusal, detector and owned-worker checks."""

import time
from dataclasses import replace

import numpy as np
import pytest

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.state import quaternion_from_euler_zyx, rotation_from_quaternion
from navigation.heading_observability import SensorSample
from navigation.heading_position_seed import position_seed
from navigation.heading_reference_sensor import HeadingReference, SimulatedHeadingReference
from navigation.heading_shadow import POSITION_MODEL, compute_heading_window
from navigation.heading_shadow_async import AsyncHeadingShadow
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL
from tests.unit.test_heading_shadow import raw, settings
from tests.unit.test_heading_shadow_async import FakeWorker, advance, configuration
from tools.study_heading_observability import analytic_fixture


def geometric_blocks(rotation, *, offset=(100.0, -50.0, 2.0), velocity=(3.0, 4.0, 1.0)):
    blocks = []
    for t in np.linspace(0.0, 20.0, 401):
        body = np.array([np.sin(t) - t, np.cos(1.4 * t) - 1.0, 0.5 * 9.80665 * t * t])
        position = (
            rotation @ body + offset + np.asarray(velocity) * t - [0.0, 0.0, 0.5 * 9.80665 * t * t]
        )
        sample = SensorSample(t, (0.0, 0.0, 9.80665), None, None, 0.0, tuple(position), 0.003)
        blocks.append((sample, body, None, None, None, None))
    return blocks


@pytest.mark.parametrize("angles", [(0.0, 0.0, 0.0), (0.25, -0.3, 1.4), (-0.4, 0.2, -2.1)])
def test_sensor_geometry_recovers_full_rotation_without_position_velocity_prior(angles):
    rotation = rotation_from_quaternion(quaternion_from_euler_zyx(*angles))
    cfg = settings()["monitor"]["calibration"]
    q, report = position_seed(geometric_blocks(rotation), cfg)
    assert report["status"] == "SEEDED"
    np.testing.assert_allclose(rotation_from_quaternion(q), rotation, atol=1e-11)
    assert np.linalg.det(rotation_from_quaternion(q)) == pytest.approx(1.0)
    other, _ = position_seed(
        geometric_blocks(rotation, offset=(-500.0, 200.0, 10.0), velocity=(-9.0, 20.0, -3.0)), cfg
    )
    np.testing.assert_allclose(rotation_from_quaternion(other), rotation, atol=1e-11)


def test_seed_does_not_consume_accelerometer_first_packet_heading_or_reference():
    cfg = settings()["monitor"]["calibration"]
    blocks = geometric_blocks(np.eye(3))
    original, _ = position_seed(blocks, cfg)
    changed = [(replace(b[0], force=(100.0, -100.0, 0.0), heading=1.7), *b[1:]) for b in blocks]
    other, _ = position_seed(changed, cfg)
    np.testing.assert_array_equal(original, other)


def test_static_or_affine_position_refuses_seed_instead_of_assuming_stationary_attitude():
    cfg = settings()["monitor"]["calibration"]
    blocks = geometric_blocks(np.eye(3))
    changed = []
    for b in blocks:
        t = b[0].time_s
        changed.append(
            (
                replace(b[0], position=(3.0 + 2 * t, -5.0 + t, 2.5)),
                np.array([0.0, 0.0, 0.5 * cfg["gravity_mps2"] * t * t]),
                *b[2:],
            )
        )
    q, report = position_seed(changed, cfg)
    assert q is None and report["status"] == "INSUFFICIENT_CURVATURE_EXCITATION"


@pytest.mark.parametrize("bad", ["nonfinite", "missing", "timeline"])
def test_malformed_position_initialization_refused(bad):
    blocks = geometric_blocks(np.eye(3))
    if bad == "nonfinite":
        blocks[1] = (replace(blocks[1][0], position=(float("nan"), 0.0, 0.0)), *blocks[1][1:])
    elif bad == "missing":
        blocks[1] = (replace(blocks[1][0], position=None), *blocks[1][1:])
    else:
        blocks[1] = (replace(blocks[1][0], time_s=0.0), *blocks[1][1:])
    with pytest.raises(ValueError):
        position_seed(blocks, settings()["monitor"]["calibration"])


def fixture():
    cfg = settings()["monitor"]
    cfg["window_s"] = 4.0
    spec = {
        "calibration": cfg["calibration"],
        "fixtures": {
            "interval_s": 0.005,
            "duration_s": 4.0,
            "true_initial_yaw_rad": 0.3,
            "bias_rad": 0.003,
            "angular_frequencies_radps": [1.0, 1.4],
        },
    }
    samples = list(analytic_fixture(spec, amplitude=2.0, seed=1, noise=False))
    samples[0] = replace(samples[0], force=(0.8, 0.0, 9.80665))
    references = tuple(
        (s.time_s, 0.301) for s in samples if abs(s.time_s * 5 - round(s.time_s * 5)) < 1e-8
    )
    return cfg, tuple(samples), references


def test_opt_in_seed_resolves_false_gravity_tilt_without_relaxing_final_gates():
    cfg, samples, references = fixture()
    old, _ = compute_heading_window(cfg, samples, references, 0.0)
    cfg["model"] = POSITION_MODEL
    fit, _ = compute_heading_window(cfg, samples, references, 0.0)
    assert old["status"] == "OUTSIDE_LOCAL_ENVELOPE"
    assert fit["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert abs(fit["end_change_rad"]) < 1e-8
    assert (
        fit["local_correction_envelope_rad"]
        < cfg["calibration"]["maximum_linearization_correction_rad"]
    )
    assert fit["whitened_residual_rms"] < cfg["decision"]["maximum_whitened_residual_rms"]


def test_new_seed_keeps_inconsistent_position_residual_refusal():
    cfg, samples, references = fixture()
    cfg["model"] = POSITION_MODEL
    changed = tuple(
        replace(s, position=(s.position[0] + (0.5 if i % 20 == 0 else -0.5), *s.position[1:]))
        if s.position is not None
        else s
        for i, s in enumerate(samples)
    )
    fit, _ = compute_heading_window(cfg, changed, references, 0.0)
    assert fit["status"] in {"MODEL_RESIDUAL_REFUSED", "OUTSIDE_LOCAL_ENVELOPE"}


def test_new_monitor_source_failure_still_precedes_ready_result():
    cfg, execution = configuration()
    cfg["monitor"]["model"] = POSITION_MODEL
    execution["model"] = NUMERIC_ONLY_MODEL
    worker = FakeWorker()
    monitor = AsyncHeadingShadow(cfg["monitor"], execution, worker=worker)
    advance(monitor, SimulatedHeadingReference(cfg["sensor"]), 0, 120)
    worker.complete()
    events = monitor.observe(raw(0.605), HeadingReference(0.605, 0.0, "changed-reference"))
    assert events[0]["status"] == "UNAVAILABLE_REFERENCE_SOURCE"
    assert events[1]["event"] == "RESULT_DISCARDED_SOURCE_INVALID"
    assert monitor.evaluations == 0
    monitor.close()


def test_real_worker_runs_opt_in_seed_and_returns_usable_result():
    cfg, samples, _ = fixture()
    cfg["model"] = POSITION_MODEL
    _, execution = configuration()
    execution.update(model=NUMERIC_ONLY_MODEL, maximum_result_age_s=4.0)
    monitor = AsyncHeadingShadow(cfg, execution)
    sensor = SimulatedHeadingReference(settings()["sensor"])
    try:
        for s in samples:
            packet = NavigationMeasurements(
                ImuMeasurement(s.time_s, np.zeros(3), np.asarray(s.force)),
                PositionFix(s.time_s, np.asarray(s.position)) if s.position is not None else None,
                HeadingFix(s.time_s, s.heading, sensor_epoch="primary")
                if s.heading is not None
                else None,
                integrated_dt_s=s.interval_s,
                delta_velocity_body_mps=s.delta_velocity,
                delta_angle_body_rad=s.delta_angle,
            )
            ref, _ = sensor.sample(s.time_s, 0.3)
            monitor.observe(packet, ref)
        deadline = time.monotonic() + 10
        while monitor.worker.results.empty() and time.monotonic() < deadline:
            time.sleep(0.01)
        last = samples[-1]
        packet = NavigationMeasurements(
            ImuMeasurement(4.005, np.zeros(3), np.asarray(last.force)),
            integrated_dt_s=0.005,
            delta_velocity_body_mps=last.delta_velocity,
            delta_angle_body_rad=last.delta_angle,
        )
        events = monitor.observe(packet, None)
        accepted = next(e for e in events if e.get("event") == "RESULT_ACCEPTED")
        assert accepted["status"] == "NO_CHANGE_EVIDENCE" and monitor.available
        assert accepted["identification"]["initialization"]["status"] == "SEEDED"
        assert accepted["worker_pid"] == monitor.worker.pid
    finally:
        monitor.close()
    assert monitor.cleanup["worker_reaped"] and monitor.cleanup["receiver_reaped"]
