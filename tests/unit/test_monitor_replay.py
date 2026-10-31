"""Recorded sensors feed the validated owner; pose/audit estimates never enter it."""

import io
import json

import pytest

from navigation.heading_shadow_rebuild import RebuildableHeadingShadow
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL
from tests.unit.test_heading_shadow_async import FakeWorker, configuration
from visualization import monitor_replay as replay


class Log:
    def __init__(self, *_):
        self.reference = io.StringIO()
        self.shadow = io.StringIO()

    def check(self):
        pass

    def close(self):
        return {"drained": True}


def source(tmp_path, monkeypatch):
    cfg, execution = configuration()
    cfg["execution"] = execution
    cfg["execution"]["model"] = NUMERIC_ONLY_MODEL
    cfg["logging"] = {}
    manifest = {
        "status": "COMPLETED",
        "physical_state_authority": "FORMAL_PYTHON_PLANT",
        "heading_bias_application_terminal": {"estimator_status": "READY"},
        "estimated_protocol": {"heading_shadow": cfg},
        "test_fixture": "SYNTHETIC_SCHEMA_TEST_NOT_PHYSICAL_EVIDENCE",
    }
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    (tmp_path / "trajectory.csv").write_text("read-only-test-pose\n")
    rows = []
    for i in range(201):
        t = round(i * 0.005, 9)
        aiding = i % 10 == 0
        rows.append(
            {
                "time_s": t,
                "source": "ESTIMATED",
                "position_fix": [0.0, 0.0, 1.0] if aiding and i != 20 else None,
                "position_fix_time_s": t,
                "heading_fix": 0.0 if aiding else None,
                "heading_sensor_epoch": "primary",
                "imu_gyro": [0.0, 0.0, 0.0],
                "imu_specific_force": [0.0, 0.0, 9.80665],
                "integrated_interval_s": 0.005 if i else 0.0,
                "delta_velocity_body_mps": [0.0, 0.0, 0.04903325] if i else None,
                "delta_angle_body_rad": [0.0, 0.0, 0.0] if i else None,
                "estimate_state": ["POISON_NOT_SENSOR"],
                "truth_state_audit_only": ["POISON_NOT_SENSOR"],
            }
        )
    (tmp_path / "estimation.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    refs = [
        {
            "delivery_time_s": round(i * 0.2, 9),
            "measurement_time_s": round(i * 0.2, 9),
            "heading_rad": 0.0,
            "sensor_epoch": "reference",
            "source": "SIMULATED_INDEPENDENT_HEADING_REFERENCE",
            "delivered": True,
        }
        for i in range(6)
    ]
    (tmp_path / "heading-reference.jsonl").write_text("".join(json.dumps(r) + "\n" for r in refs))
    worker = FakeWorker()

    def owner(config, **_):
        return None, RebuildableHeadingShadow(config["monitor"], config["execution"], worker=worker)

    monkeypatch.setattr(replay, "validate_shadow", owner)
    monkeypatch.setattr(replay, "ProcessShadowLog", Log)
    return replay.SensorMonitorReplay(tmp_path, tmp_path / "new-log"), worker


def test_explicit_queue_waits_for_current_sensor_boundary_and_then_new_window(
    tmp_path, monkeypatch
):
    bridge, worker = source(tmp_path, monkeypatch)
    try:
        bridge.advance_to(0.15)
        assert bridge.snapshot(0.15)["rebuild_allowed"]
        message = {
            "request_id": "test-request",
            "expected_record_id": "INITIAL",
            "reason": "explicit test",
        }
        assert bridge.queue_rebuild(message, 0.15)[0]
        assert bridge.snapshot(0.15)["rebuild_phase"] == "QUEUED"
        assert bridge.monitor.record_id == "INITIAL"
        assert not bridge.queue_rebuild({**message, "request_id": "duplicate"}, 0.15)[0]
        bridge.advance_to(0.2)
        assert (
            bridge.monitor.record_origin_s == 0.2 and bridge.monitor.record_id == "ui-test-request"
        )
        assert bridge.snapshot(0.2)["rebuild_phase"] == "WARMUP"
        bridge.advance_to(0.795)
        assert not worker.jobs
        bridge.advance_to(0.8)
        assert len(worker.jobs) == 1
        worker.complete()
        bridge.poll()
        state = bridge.snapshot(0.8)
        assert state["available"] and state["rebuild_phase"] == "VALIDATED"
        assert not state["rebuild_allowed"]
        assert worker.jobs[0]["packed_samples"][0, 0] == 0.2
        assert bridge.monitor.rebuild_verification is not None
        assert not bridge.queue_rebuild({**message, "expected_record_id": "ui-test-request"}, 0.8)[
            0
        ]
    finally:
        report = bridge.close()
    assert report["source_files_unchanged"]


def test_stale_record_identity_cannot_queue_a_new_action(tmp_path, monkeypatch):
    bridge, _ = source(tmp_path, monkeypatch)
    try:
        bridge.advance_to(0.15)
        accepted, reason = bridge.queue_rebuild(
            {"request_id": "x", "expected_record_id": "retired"}, 0.15
        )
        assert not accepted and "record changed" in reason and bridge.pending is None
    finally:
        bridge.close()


def test_unreturned_position_and_closed_source_never_admit_rebuild(tmp_path, monkeypatch):
    bridge, _ = source(tmp_path, monkeypatch)
    bridge.advance_to(0.1)
    assert bridge.snapshot(0.1)["rebuild_block_reason"] == "POSITION_NOT_RETURNED"
    bridge.close()
    assert not bridge.snapshot(0.1)["rebuild_allowed"]
    with pytest.raises(RuntimeError):
        bridge.advance_to(0.2)


def test_source_modification_is_detected_without_rewriting_recording(tmp_path, monkeypatch):
    bridge, _ = source(tmp_path, monkeypatch)
    bridge.advance_to(0.005)
    (tmp_path / "trajectory.csv").write_text("changed outside the bridge\n")
    assert not bridge.close()["source_files_unchanged"]
