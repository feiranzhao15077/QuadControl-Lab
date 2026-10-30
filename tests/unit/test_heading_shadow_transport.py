"""Packed windows preserve every float/missing field and own immutable snapshots."""

import copy
import os
import time
from dataclasses import fields

import numpy as np
import pytest

from navigation.heading_observability import SensorSample
from navigation.heading_reference_sensor import HeadingReference, SimulatedHeadingReference
from navigation.heading_shadow import compute_heading_window
from navigation.heading_shadow_async import AsyncHeadingShadow
from navigation.heading_shadow_transport import (
    NUMERIC_ONLY_MODEL,
    PACKED_MODEL,
    NumericWindow,
    unpack_window,
)
from tests.unit.test_heading_shadow import raw, settings
from tests.unit.test_heading_shadow_async import FakeWorker, advance, configuration
from tools.study_heading_observability import analytic_fixture


def sample(t):
    return SensorSample(
        t,
        (-0.0, 1e-300, 9.80665),
        None if t == 0 else (0.0, -0.0, 0.04903325),
        None if t == 0 else (1e-15, 0.0, -0.0),
        0.0 if t == 0 else 0.005,
        (-0.0, 1.2345678901234567, 2.5) if t == 0 else None,
        -0.0 if t == 0 else None,
    )


def assert_same_sample(a, b):
    for field in fields(SensorSample):
        x, y = getattr(a, field.name), getattr(b, field.name)
        if x is None:
            assert y is None
        else:
            assert (
                np.asarray(x, dtype=np.float64).tobytes()
                == np.asarray(y, dtype=np.float64).tobytes()
            )


def test_lossless_roundtrip_including_signed_zero_and_missing_values():
    ring = NumericWindow(4)
    original = [sample(0.0), sample(0.005), sample(0.01)]
    for value in original:
        ring.append(value)
    decoded, refs = unpack_window(ring.snapshot(), np.array([[0.0, -0.0]], dtype=np.float64))
    for a, b in zip(original, decoded, strict=True):
        assert_same_sample(a, b)
    assert np.asarray(refs).tobytes() == np.array([[0.0, -0.0]], dtype=np.float64).tobytes()


def test_wraparound_snapshots_own_data_and_do_not_mutate_with_future_samples():
    ring = NumericWindow(4)
    for index in range(8):
        ring.append(sample(index * 0.005))
    snapshot = ring.snapshot()
    saved = snapshot.copy()
    assert snapshot[:, 0].tolist() == [0.02, 0.025, 0.03, 0.035]
    assert not np.shares_memory(snapshot, ring.data) and not snapshot.flags.writeable
    ring.append(sample(0.04))
    np.testing.assert_array_equal(snapshot, saved)


@pytest.mark.parametrize("kind", ["shape", "dtype", "nan", "fractional_mask", "invalid_mask"])
def test_bad_packed_sensor_payload_refused(kind):
    values = np.zeros((4, 16), dtype=np.float64)
    if kind == "shape":
        values = values[:, :15]
    elif kind == "dtype":
        values = values.astype(np.float32)
    elif kind == "nan":
        values[0, 2] = float("nan")
    elif kind == "fractional_mask":
        values[0, 15] = 0.5
    else:
        values[0, 15] = 16.0
    with pytest.raises(ValueError):
        unpack_window(values, np.zeros((4, 2)))


@pytest.mark.parametrize("bad", [np.zeros((4, 1)), np.array([[0.0, float("nan")]])])
def test_bad_packed_reference_refused(bad):
    with pytest.raises(ValueError):
        unpack_window(np.zeros((4, 16)), bad)


def test_packed_and_object_windows_produce_identical_fitted_numbers():
    config = settings()["monitor"]
    config["window_s"] = 4.0
    fixture = {
        "calibration": config["calibration"],
        "fixtures": {
            "interval_s": 0.005,
            "duration_s": 4.0,
            "true_initial_yaw_rad": 0.3,
            "bias_rad": 0.003,
            "angular_frequencies_radps": [1.0, 1.4],
        },
    }
    samples = analytic_fixture(fixture, amplitude=2.0, seed=1, noise=False)
    references = tuple(
        (s.time_s, 0.301) for s in samples if abs(s.time_s * 5 - round(s.time_s * 5)) < 1e-8
    )
    ring = NumericWindow(len(samples))
    for value in samples:
        ring.append(value)
    decoded, other_refs = unpack_window(ring.snapshot(), np.asarray(references, dtype=np.float64))
    original, _ = compute_heading_window(config, samples, references, 0.0)
    packed, _ = compute_heading_window(config, decoded, other_refs, 0.0)
    assert original == packed


def test_async_packed_queued_snapshot_survives_ring_overwrites():
    cfg, execution = configuration()
    execution["model"] = PACKED_MODEL
    worker = FakeWorker()
    monitor = AsyncHeadingShadow(cfg["monitor"], execution, worker=worker)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    advance(monitor, sensor, 0, 120)
    job = worker.jobs[0]
    saved = job["packed_samples"].copy()
    assert "samples" not in job
    advance(monitor, sensor, 121, 240)
    np.testing.assert_array_equal(job["packed_samples"], saved)
    assert monitor.numeric_window.count == 121 and monitor.maximum_pending_jobs == 1
    monitor.close()


@pytest.mark.parametrize("model", [PACKED_MODEL, NUMERIC_ONLY_MODEL])
def test_real_packed_worker_reconstructs_sensors_and_keeps_identity(model):
    cfg, execution = configuration()
    execution["model"] = model
    monitor = AsyncHeadingShadow(cfg["monitor"], execution)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    try:
        advance(monitor, sensor, 0, 120)
        expected = copy.deepcopy(monitor.running["metadata"])
        deadline = time.monotonic() + 10
        result = None
        while result is None and time.monotonic() < deadline:
            result = monitor.worker.poll()
            if result is None:
                time.sleep(0.01)
        assert result is not None and result["error"] is None
        assert result["metadata"] == expected and result["worker_pid"] != os.getpid()
    finally:
        monitor.close()
    assert monitor.cleanup["worker_reaped"] and monitor.cleanup["receiver_reaped"]


def test_numeric_only_direct_packets_match_v2_including_wrapped_pending_windows():
    cfg, execution = configuration()
    monitors = []
    for model in (PACKED_MODEL, NUMERIC_ONLY_MODEL):
        execution["model"] = model
        monitor = AsyncHeadingShadow(cfg["monitor"], execution, worker=FakeWorker())
        advance(monitor, SimulatedHeadingReference(cfg["sensor"]), 0, 240)
        monitors.append(monitor)
    a, b = monitors
    for original, direct in ((a.worker.jobs[0], b.worker.jobs[0]), (a.pending, b.pending)):
        for key in ("packed_samples", "packed_references"):
            assert original[key].tobytes() == direct[key].tobytes()
    assert len(a.samples) == 121 and len(b.samples) == 0
    assert b.pending["metadata"]["window_start_s"] == pytest.approx(0.6)
    for monitor in monitors:
        monitor.close()


def test_numeric_only_10001_packets_never_construct_or_retain_parent_sensor_samples(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Parent constructed a SensorSample")

    monkeypatch.setattr("navigation.heading_shadow.SensorSample", forbidden)
    cfg, execution = configuration()
    cfg["monitor"].update(window_s=20.0, evaluation_period_s=5.0)
    execution["model"] = NUMERIC_ONLY_MODEL
    monitor = AsyncHeadingShadow(cfg["monitor"], execution, worker=FakeWorker(), clock=lambda: 0)
    advance(monitor, SimulatedHeadingReference(cfg["sensor"]), 0, 10000)
    report = monitor.report()
    assert not report["latched"] and report["retained_python_sensor_samples"] == 0
    assert report["maximum_buffered_samples"] == report["numeric_ring_capacity"] == 4001
    assert len(monitor.worker.jobs) == 1 and monitor.pending_replacements == 5
    assert monitor.pending["metadata"]["window_end_s"] == 50.0
    assert len(monitor.references) <= 101
    assert monitor.numeric_window.snapshot()[:, 0].tolist() == [
        i * 0.005 for i in range(6000, 10001)
    ]
    monitor.close()


@pytest.mark.parametrize("fault", ["reference", "primary", "timeline", "result_age", "identity"])
def test_numeric_only_preserves_source_and_result_refusal(fault):
    from dataclasses import replace

    cfg, execution = configuration()
    execution["model"] = NUMERIC_ONLY_MODEL
    worker = FakeWorker()
    monitor = AsyncHeadingShadow(cfg["monitor"], execution, worker=worker)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    advance(monitor, sensor, 0, 120)
    packet, reference = raw(0.605), None
    expected = {
        "reference": "UNAVAILABLE_REFERENCE_SOURCE",
        "primary": "UNAVAILABLE_PRIMARY_SOURCE",
        "timeline": "UNAVAILABLE_RAW_TIMELINE",
        "result_age": "UNAVAILABLE_RESULT_AGE",
        "identity": "UNAVAILABLE_RESULT_IDENTITY",
    }[fault]
    if fault == "reference":
        reference = HeadingReference(0.605, 0.0, "changed-reference")
    elif fault == "primary":
        packet = raw(0.65)
        packet = replace(packet, heading=replace(packet.heading, sensor_epoch="changed"))
        advance(monitor, sensor, 121, 129)
    elif fault == "timeline":
        packet = raw(0.61)
    elif fault == "result_age":
        advance(monitor, sensor, 121, 151)
        packet = raw(0.76)
    if fault == "identity":
        metadata = dict(worker.jobs[0]["metadata"], job_id=999)
        worker.complete(metadata=metadata)
    else:
        worker.complete()
    events = monitor.observe(packet, reference)
    assert monitor.status == expected and monitor.evaluations == 0
    if fault in {"reference", "primary", "timeline"}:
        assert events[-1]["event"] == "RESULT_DISCARDED_SOURCE_INVALID"
    monitor.close()
