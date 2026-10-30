"""Owned logger ordering, immutable snapshots, bounded failure and primary isolation."""

import io
import json
import os
import time
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.heading_shadow import validate_shadow
from navigation.heading_shadow_log import MODEL, ProcessShadowLog, validate_logging, write_record
from navigation.sensing import EstimatedNavigationStream
from tests.unit.test_heading_shadow import raw, settings


def configuration(**changes):
    return {
        "model": MODEL,
        "capacity": 64,
        "maximum_record_bytes": 65536,
        "close_timeout_s": 0.5,
        "worker_fault": None,
        **changes,
    }


def test_two_trace_json_bytes_order_and_owned_drain_match_inline(tmp_path):
    records = [{"index": i, "nested": {"values": [-0.0, None, True, "航向"]}} for i in range(30)]
    log = ProcessShadowLog(tmp_path, configuration())
    try:
        for i, record in enumerate(records):
            write_record(log.reference if i % 2 == 0 else log.shadow, record)
    finally:
        report = log.close()
    assert report["drained"] and report["written"] == report["submitted"] == 30
    assert report["worker_reaped"] and report["sender_reaped"]
    assert report["logger_pid"] != os.getpid()
    for channel, name in enumerate(("heading-reference.jsonl", "heading-shadow.jsonl")):
        with (tmp_path / name).open(encoding="utf-8") as stream:
            assert stream.read() == "".join(
                json.dumps(row) + "\n" for i, row in enumerate(records) if i % 2 == channel
            )
    assert log.close() is report


def test_snapshot_owns_nested_values_before_background_transfer(tmp_path):
    log = ProcessShadowLog(tmp_path, configuration(worker_fault={"kind": "DELAY", "seconds": 0.05}))
    record = {"values": [1, 2]}
    try:
        log.reference.write_record(record)
        record["values"][0] = 99
    finally:
        report = log.close()
    assert report["drained"]
    assert json.loads((tmp_path / "heading-reference.jsonl").read_text()) == {"values": [1, 2]}


def test_backpressure_never_waits_and_stuck_owned_worker_is_reaped(tmp_path):
    log = ProcessShadowLog(
        tmp_path, configuration(capacity=2, worker_fault={"kind": "DELAY", "seconds": 2.0})
    )
    try:
        log.reference.write_record({"i": 1})
        log.reference.write_record({"i": 2})
        started = time.perf_counter()
        with pytest.raises(RuntimeError, match="backlog exhausted"):
            log.reference.write_record({"i": 3})
        assert time.perf_counter() - started < 0.1
    finally:
        report = log.close()
    assert report["maximum_pending_records"] == 2
    assert not report["drained"] and report["terminated"]
    assert report["worker_reaped"] and report["sender_reaped"] and report["close_wall_s"] < 2


def test_child_serialization_error_is_visible_and_cannot_report_drained(tmp_path):
    log = ProcessShadowLog(tmp_path, configuration())
    try:
        log.reference.write_record({"not_json": {1, 2}})
        limit = time.monotonic() + 5
        while not log.failed.value and time.monotonic() < limit:
            time.sleep(0.01)
        with pytest.raises(RuntimeError, match="unavailable"):
            log.check()
    finally:
        report = log.close()
    assert report["worker_error"] and not report["drained"]
    assert report["worker_reaped"] and report["sender_reaped"]


def test_oversized_record_refused_before_consuming_capacity(tmp_path):
    log = ProcessShadowLog(tmp_path, configuration(maximum_record_bytes=1024))
    try:
        with pytest.raises(ValueError, match="size"):
            log.reference.write_record({"value": "x" * 2000})
        log.reference.write_record({"valid": True})
    finally:
        report = log.close()
    assert report["drained"] and report["submitted"] == 1


def test_logger_loss_latches_shadow_unavailable_without_touching_primary(tmp_path):
    log = ProcessShadowLog(tmp_path, configuration())
    stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
    stream.shadow_sensor, stream.heading_shadow = validate_shadow(settings())
    stream.shadow_log = log
    stream.reference_trace, stream.shadow_trace = log.reference, log.shadow
    sentinel = object()
    stream.filter = sentinel
    packet = raw(0.0)
    saved = packet.imu.specific_force_body_mps2.copy()
    try:
        log.process.terminate()
        log.process.join(timeout=1)
        stream._observe_heading_shadow(
            packet,
            SimpleNamespace(
                time_s=0.0, state=SimpleNamespace(attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]))
            ),
        )
        assert stream.filter is sentinel
        np.testing.assert_array_equal(packet.imu.specific_force_body_mps2, saved)
        assert stream.heading_shadow.latched and not stream.heading_shadow.available
        assert stream.heading_shadow.status == "UNAVAILABLE_PROCESSING_ERROR"
    finally:
        report = log.close()
    assert not report["drained"] and report["worker_reaped"] and report["sender_reaped"]


@pytest.mark.parametrize(
    "change",
    [
        {"capacity": 0},
        {"maximum_record_bytes": 0},
        {"close_timeout_s": float("nan")},
        {"worker_fault": {"kind": "OTHER"}},
    ],
)
def test_invalid_logger_config_refused_before_spawn(change):
    with pytest.raises(ValueError):
        validate_logging(configuration(**change))


def test_inline_helper_keeps_legacy_output_and_flush():
    trace = io.StringIO()
    record = {"status": "WARMUP", "time_s": 0.0}
    write_record(trace, record)
    assert trace.getvalue() == json.dumps(record) + "\n"
