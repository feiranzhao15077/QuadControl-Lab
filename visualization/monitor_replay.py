"""Recompute the optional monitor from read-only recorded sensor inputs.

The aircraft always follows the committed recorded trajectory. Operator commands
only affect this fresh monitor instance; no primary estimator/plant is running.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from navigation.heading_reference_sensor import HeadingReference
from navigation.heading_shadow import REBUILD_POSITION_MODEL, validate_shadow
from navigation.heading_shadow_log import ProcessShadowLog, write_record
from visualization.heading_monitor import MonitorDisplay


class SensorMonitorReplay:
    def __init__(self, folder: Path, output_folder: Path):
        self.folder = folder
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
        protocol = manifest["estimated_protocol"]
        if (
            manifest["status"] != "COMPLETED"
            or manifest["physical_state_authority"] != "FORMAL_PYTHON_PLANT"
        ):
            raise ValueError("Monitor recompute requires a completed formal-plant recording")
        terminal = manifest.get("heading_bias_application_terminal", {})
        if terminal.get("estimator_status") != "READY" or "position_recovery" in protocol:
            raise ValueError("Monitor recompute requires a ready, non-failover recorded primary")
        self.config = copy.deepcopy(protocol["heading_shadow"])
        self.config["monitor"]["model"] = REBUILD_POSITION_MODEL
        self.config["rebuild_requests"] = []  # Prior scripted commands are history, not new intent.
        self.input_sha256 = {
            name: hashlib.sha256((folder / name).read_bytes()).hexdigest()
            for name in (
                "manifest.json",
                "trajectory.csv",
                "estimation.jsonl",
                "heading-reference.jsonl",
            )
        }
        self.references = {}
        for line in (folder / "heading-reference.jsonl").read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            key = round(float(row["delivery_time_s"]), 9)
            if key in self.references:
                raise ValueError("Repeated recorded reference time")
            self.references[key] = row
        self._stream = (folder / "estimation.jsonl").open(encoding="utf-8")
        self._next = None
        self._read_next()
        _, self.monitor = validate_shadow(self.config, activate=True)
        try:
            self.logger = ProcessShadowLog(output_folder, self.config["logging"])
        except Exception:
            self.monitor.close()
            self._stream.close()
            raise
        self.pending = None
        self.last_request_event = None
        self.last_position_time = self.last_heading_time = self.last_reference_time = None
        self.last_time = None
        self.closed = False
        self.final_report = None

    def _read_next(self):
        line = self._stream.readline()
        self._next = json.loads(line) if line else None

    def _events(self, events):
        for event in events:
            if event.get("event") in {"REBUILD_STARTED", "REBUILD_REJECTED", "REBUILD_VALIDATED"}:
                self.last_request_event = copy.deepcopy(event)
            write_record(self.logger.shadow, event)

    def advance_to(self, time_s: float):
        if self.closed:
            raise RuntimeError("Monitor replay is closed")
        while self._next is not None and self._next["time_s"] <= time_s + 1e-9:
            row = self._next
            t = float(row["time_s"])
            if row["source"] != "ESTIMATED" or (
                self.last_time is not None
                and abs(t - self.last_time - self.config["monitor"]["imu_period_s"]) > 1e-9
            ):
                raise ValueError("Recorded sensor provenance/timeline is inconsistent")
            position = None
            if row["position_fix"] is not None:
                position = PositionFix(
                    float(row.get("position_fix_time_s", t)), np.asarray(row["position_fix"])
                )
                self.last_position_time = position.time_s
            heading = None
            if row["heading_fix"] is not None:
                heading = HeadingFix(
                    t, row["heading_fix"], sensor_epoch=row["heading_sensor_epoch"]
                )
                self.last_heading_time = t
            packet = NavigationMeasurements(
                ImuMeasurement(
                    t, np.asarray(row["imu_gyro"]), np.asarray(row["imu_specific_force"])
                ),
                position,
                heading,
                integrated_dt_s=row["integrated_interval_s"],
                delta_velocity_body_mps=row["delta_velocity_body_mps"],
                delta_angle_body_rad=row["delta_angle_body_rad"],
            )
            reference = None
            ref_record = self.references.get(round(t, 9))
            if ref_record is not None:
                write_record(self.logger.reference, ref_record)
                if ref_record["delivered"]:
                    reference = HeadingReference(
                        ref_record["measurement_time_s"],
                        ref_record["heading_rad"],
                        ref_record["sensor_epoch"],
                        source=ref_record["source"],
                    )
                    self.last_reference_time = reference.time_s
            self.logger.check()
            if self.pending is not None and t >= self.pending["target_time_s"] - 1e-9:
                request = self.pending
                self.pending = None
                result = self.monitor.request_rebuild(
                    {
                        "time_s": request["target_time_s"],
                        "record_id": request["new_record_id"],
                        "reason": request["reason"],
                    },
                    packet,
                    reference,
                    primary_status="READY",
                )
                self._events([result])
            self._events(self.monitor.observe(packet, reference))
            self.last_time = t
            self._read_next()

    def poll(self):
        if not self.closed and self.last_time is not None:
            self.logger.check()
            self._events(self.monitor.poll_current(self.last_time))

    def block_reason(self, now: float) -> str:
        m = self.monitor
        if self.closed:
            return "RECORDING_FINISHED"
        if self.pending:
            return "REQUEST_QUEUED"
        if m.rebuild_history:
            return "BUDGET_EXHAUSTED"
        if not m.latched or m.last_failure["status"] != "UNAVAILABLE_POSITION_AID":
            return "NO_POSITION_LOSS_LATCH"
        if (
            self.last_position_time is None
            or self.last_position_time <= m.last_failure["time_s"] + 1e-9
            or now - self.last_position_time
            > self.config["monitor"]["calibration"]["sample_period_s"] + 1e-9
        ):
            return "POSITION_NOT_RETURNED"
        if (
            self.last_heading_time is None
            or now - self.last_heading_time
            > self.config["monitor"]["calibration"]["sample_period_s"] + 1e-9
            or self.last_reference_time is None
            or now - self.last_reference_time
            > self.config["monitor"]["maximum_reference_age_s"] + 1e-9
        ):
            return "CURRENT_AIDS_REQUIRED"
        if m.running is not None or m.pending is not None or not m.worker.alive():
            return "WORKER_BUSY"
        return "ELIGIBLE"

    def queue_rebuild(self, message: dict, now: float) -> tuple[bool, str]:
        if message.get("expected_record_id") != self.monitor.record_id:
            return False, "record changed; refresh before requesting"
        reason = self.block_reason(now)
        if reason != "ELIGIBLE":
            return False, reason
        request_id = message["request_id"]
        why = message.get("reason", "Explicit Viewer request")
        if not isinstance(why, str) or not why.strip() or len(why) > 256:
            return False, "invalid request reason"
        period = self.config["sensor"]["period_s"]
        target = round((math.floor((now + 1e-9) / period) + 1) * period, 9)
        self.pending = {
            "request_id": request_id,
            "target_time_s": target,
            "new_record_id": "ui-" + request_id[:24],
            "reason": why,
        }
        return True, "queued for the next synchronized sensor boundary"

    def snapshot(self, now: float) -> dict:
        m = self.monitor
        metadata = m.accepted_metadata
        phase = (
            "QUEUED"
            if self.pending
            else "VALIDATED"
            if m.rebuild_verification
            else "WARMUP"
            if m.rebuild_history
            else "REJECTED"
            if self.last_request_event and self.last_request_event["event"] == "REBUILD_REJECTED"
            else "REQUIRED"
            if m.latched
            else "NOT_REQUESTED"
        )
        block = self.block_reason(now)
        return MonitorDisplay(
            m.config["model"],
            m.status,
            m.current_time,
            available=m.available,
            latched=m.latched,
            record_id=m.record_id,
            record_origin_s=m.record_origin_s,
            has_window=metadata is not None,
            window_start_s=metadata["window_start_s"] if metadata else 0.0,
            window_end_s=metadata["window_end_s"] if metadata else 0.0,
            window_s=m.config["window_s"],
            maximum_result_age_s=m.execution["maximum_result_age_s"],
            rebuild_phase=phase,
            rebuild_allowed=block == "ELIGIBLE",
            rebuild_block_reason=block,
            last_rejection=self.last_request_event.get("rejection_reason", "")
            if self.last_request_event
            else "",
            operation_mode="SENSOR_RECOMPUTE",
        ).payload(now)

    def close(self):
        if self.closed:
            return self.final_report
        self.pending = None
        event = self.monitor.close()
        if event:
            self._events([event])
        logging = self.logger.close()
        self._stream.close()
        self.closed = True
        self.final_report = {
            "scope": "RECORDED_SENSORS_MONITOR_RECOMPUTE_NO_LIVE_PRIMARY_OR_PLANT",
            "input_sha256": self.input_sha256,
            "monitor": self.monitor.report(),
            "logging": logging,
            "source_files_unchanged": all(
                hashlib.sha256((self.folder / n).read_bytes()).hexdigest() == h
                for n, h in self.input_sha256.items()
            ),
        }
        return self.final_report
