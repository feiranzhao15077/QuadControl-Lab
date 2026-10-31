"""Explicit fresh-record fences, rejection preconditions and stale-result isolation."""

from dataclasses import replace

import numpy as np
import pytest

from navigation.heading_reference_sensor import HeadingReference, SimulatedHeadingReference
from navigation.heading_shadow import (
    REBUILD_POSITION_MODEL,
    compute_heading_window,
    validate_shadow,
)
from navigation.heading_shadow_rebuild import RebuildableHeadingShadow, validate_rebuild_requests
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL
from tests.unit.test_heading_position_seed import fixture as analytic_fixture
from tests.unit.test_heading_shadow import raw
from tests.unit.test_heading_shadow_async import FakeWorker, advance, configuration


def setup():
    cfg, execution = configuration()
    cfg["monitor"]["model"] = REBUILD_POSITION_MODEL
    execution["model"] = NUMERIC_ONLY_MODEL
    worker = FakeWorker()
    monitor = RebuildableHeadingShadow(cfg["monitor"], execution, worker=worker)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    advance(monitor, sensor, 0, 120)
    worker.complete()
    advance(monitor, sensor, 121, 129)
    fix, _ = sensor.sample(0.65, 0.0)
    monitor.observe(replace(raw(0.65), position=None), fix)
    advance(monitor, sensor, 131, 159)
    request = {"time_s": 0.8, "record_id": "REBUILT_1", "reason": "Explicit fresh-record test"}
    packet = raw(0.8)
    fix, _ = sensor.sample(0.8, 0.0)
    return monitor, sensor, worker, request, packet, fix


def test_rebuild_requires_fresh_window_and_keeps_main_packet_unchanged():
    m, s, w, r, p, f = setup()
    try:
        old_job = w.jobs[-1]
        old_delta = p.delta_angle_body_rad.copy()
        event = m.request_rebuild(r, p, f, primary_status="READY")
        assert event["event"] == "REBUILD_STARTED" and not m.available
        assert m.generation == 2 and m.numeric_window.count == 0 and not m.references
        assert m.accepted_metadata is None and m.record_id == "REBUILT_1"
        m.observe(p, f)
        assert p.integrated_dt_s == 0.005
        np.testing.assert_array_equal(p.delta_angle_body_rad, old_delta)
        first = m.numeric_window.snapshot()[0]
        assert first[0] == 0.8 and first[10] == 0 and int(first[15]) == 12
        advance(m, s, 161, 279)
        assert len(w.jobs) == 1 and not m.available
        advance(m, s, 280, 280)
        new = w.jobs[-1]
        assert new["metadata"]["record_id"] == "REBUILT_1" and new["metadata"]["generation"] == 2
        assert new["metadata"]["window_start_s"] == pytest.approx(0.8)
        assert new["metadata"]["window_end_s"] == pytest.approx(1.4)
        assert new["metadata"]["job_id"] > old_job["metadata"]["job_id"]
        assert new["packed_samples"][0, 0] == 0.8
        assert np.min(new["packed_references"][:, 0]) >= 0.8
        w.complete()
        events = advance(m, s, 281, 281)
        assert events[0]["event"] == "RESULT_ACCEPTED" and m.available
        assert events[0]["metadata"]["record_origin_s"] == 0.8
        assert events[1]["event"] == "REBUILD_VALIDATED"
        assert m.rebuild_verification["metadata"]["window_start_s"] == pytest.approx(0.8)
    finally:
        m.close()


@pytest.mark.parametrize(
    "bad",
    [
        "primary_invalid",
        "missing_position",
        "missing_heading",
        "missing_reference",
        "primary_epoch",
        "reference_epoch",
        "request_time",
        "worker_busy",
        "worker_dead",
        "queued_old_result",
        "wrong_latched_failure",
    ],
)
def test_rejected_requests_cannot_clear_failure_or_reuse_old_samples(bad):
    m, _, w, r, p, f = setup()
    try:
        status = "READY"
        if bad == "primary_invalid":
            status = "INVALID"
        elif bad == "missing_position":
            p = replace(p, position=None)
        elif bad == "missing_heading":
            p = replace(p, heading=None)
        elif bad == "missing_reference":
            f = None
        elif bad == "primary_epoch":
            p = replace(p, heading=replace(p.heading, sensor_epoch="wrong"))
        elif bad == "reference_epoch":
            f = HeadingReference(0.8, 0.0, "wrong")
        elif bad == "request_time":
            r["time_s"] = 0.805
        elif bad == "worker_busy":
            m.running = {"metadata": w.jobs[-1]["metadata"]}
        elif bad == "worker_dead":
            w.living = False
        elif bad == "queued_old_result":
            w.complete()
        else:
            m.last_failure["status"] = "UNAVAILABLE_REFERENCE_SOURCE"
        count = m.numeric_window.count
        event = m.request_rebuild(r, p, f, primary_status=status)
        assert event["event"] == "REBUILD_REJECTED"
        assert m.latched and not m.available and m.record_id == "INITIAL" and m.generation == 1
        assert m.numeric_window.count == count and not m.rebuild_history
    finally:
        m.close()


def test_duplicate_old_result_after_rebuild_cannot_certify_the_new_record():
    m, s, w, r, p, f = setup()
    try:
        old = w.jobs[-1]
        m.request_rebuild(r, p, f, primary_status="READY")
        m.observe(p, f)
        advance(m, s, 161, 280)
        w.complete(job=old)
        events = advance(m, s, 281, 281)
        assert not any(e.get("event") == "RESULT_ACCEPTED" for e in events)
        assert m.latched and not m.available and m.status == "UNAVAILABLE_RESULT_IDENTITY"
    finally:
        m.close()


def test_repeated_rebuild_and_closed_monitor_are_refused():
    m, _, _, r, p, f = setup()
    m.request_rebuild(r, p, f, primary_status="READY")
    m.observe(p, f)
    event = m.request_rebuild({**r, "record_id": "OTHER"}, p, f, primary_status="READY")
    assert event["rejection_reason"] == "REBUILD_BUDGET_EXHAUSTED"
    m.close()
    assert (
        m.request_rebuild(r, p, f, primary_status="READY")["rejection_reason"] == "MONITOR_CLOSED"
    )
    assert m.observe(p, f) == []


@pytest.mark.parametrize(
    "requests",
    [
        [{"time_s": 1.0, "record_id": "INITIAL", "reason": "x"}],
        [{"time_s": 1.0, "record_id": "new", "reason": ""}],
        [{"time_s": float("nan"), "record_id": "new", "reason": "x"}],
        [{}, {}],
    ],
)
def test_invalid_request_schema_refused(requests):
    with pytest.raises(ValueError):
        validate_rebuild_requests(requests)


def test_legacy_mode_cannot_silently_enable_rebuilding():
    cfg, execution = configuration()
    cfg["execution"] = execution
    cfg["rebuild_requests"] = []
    with pytest.raises(ValueError, match="explicit rebuild model"):
        validate_shadow(cfg)


def test_sensor_solver_uses_new_record_time_not_global_flight_time():
    cfg, samples, refs = analytic_fixture()
    cfg["model"] = REBUILD_POSITION_MODEL
    original, _ = compute_heading_window(cfg, samples, refs, 0.0)
    shifted = tuple(replace(s, time_s=s.time_s + 64.0) for s in samples)
    fit, _ = compute_heading_window(cfg, shifted, tuple((t + 64.0, v) for t, v in refs), 64.0)
    assert fit["status"] == original["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert fit["end_change_rad"] == pytest.approx(original["end_change_rad"], abs=1e-9)
    assert fit["local_correction_envelope_rad"] == pytest.approx(
        original["local_correction_envelope_rad"], abs=1e-9
    )
