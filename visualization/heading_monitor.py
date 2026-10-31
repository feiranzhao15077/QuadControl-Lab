"""Read-only, bounded monitor telemetry. Display data never grants control authority."""

from __future__ import annotations

import hashlib
import json
import math
from bisect import bisect_right
from dataclasses import asdict, dataclass
from pathlib import Path

MONITOR_SCHEMA = "quadcontrol.heading-monitor-display.v1"
AUTHORITY = "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION"
OPERATIONS = {"RECORDED_LOG", "SENSOR_RECOMPUTE", "LIVE_AUTONOMY"}


@dataclass(frozen=True, slots=True)
class MonitorDisplay:
    model: str
    status: str
    observed_time_s: float
    available: bool = False
    latched: bool = False
    record_id: str = ""
    record_origin_s: float = 0.0
    has_window: bool = False
    window_start_s: float = 0.0
    window_end_s: float = 0.0
    window_s: float = 20.0
    maximum_result_age_s: float = 4.0
    rebuild_phase: str = "NOT_REQUESTED"
    rebuild_allowed: bool = False
    rebuild_block_reason: str = "READ_ONLY_RECORDING"
    last_rejection: str = ""
    operation_mode: str = "RECORDED_LOG"
    schema: str = MONITOR_SCHEMA
    authority: str = AUTHORITY

    def payload(self, at_time_s: float) -> dict:
        result = asdict(self)
        if result["available"] and at_time_s - self.window_end_s > self.maximum_result_age_s + 1e-9:
            result.update(available=False, status="UNAVAILABLE_RESULT_AGE")
        validate_monitor(result, at_time_s)
        return result


def validate_monitor(value: dict | None, at_time_s: float) -> None:
    if value is None:
        return
    if (
        not isinstance(value, dict)
        or value.get("schema") != MONITOR_SCHEMA
        or value.get("authority") != AUTHORITY
    ):
        raise ValueError("Unknown monitor display contract")
    for name in ("available", "latched", "has_window", "rebuild_allowed"):
        if type(value.get(name)) is not bool:
            raise ValueError("Monitor flags must be explicit booleans")
    for name in (
        "observed_time_s",
        "record_origin_s",
        "window_start_s",
        "window_end_s",
        "window_s",
        "maximum_result_age_s",
    ):
        if (
            type(value.get(name)) not in (int, float)
            or not math.isfinite(value[name])
            or value[name] < 0
        ):
            raise ValueError("Invalid monitor timestamp")
    if value["observed_time_s"] > at_time_s + 1e-9 or value["record_origin_s"] > at_time_s + 1e-9:
        raise ValueError("Future monitor observation")
    if (
        value["window_s"] <= 0
        or value["maximum_result_age_s"] <= 0
        or value.get("operation_mode") not in OPERATIONS
    ):
        raise ValueError("Invalid monitor timing or operation mode")
    for name in ("model", "status", "rebuild_phase", "rebuild_block_reason"):
        if not isinstance(value.get(name), str) or not 0 < len(value[name]) <= 160:
            raise ValueError("Missing or unbounded monitor label")
    if (
        not isinstance(value.get("record_id"), str)
        or len(value["record_id"]) > 64
        or not isinstance(value.get("last_rejection"), str)
        or len(value["last_rejection"]) > 256
    ):
        raise ValueError("Invalid monitor record label")
    if value["has_window"] and not (
        value["record_origin_s"] - 1e-9
        <= value["window_start_s"]
        <= value["window_end_s"]
        <= at_time_s + 1e-9
    ):
        raise ValueError("Monitor window crosses its record or display time")
    if value["available"] and (
        value["latched"]
        or not value["has_window"]
        or value["status"] not in {"NO_CHANGE_EVIDENCE", "HEADING_DISAGREEMENT"}
        or at_time_s - value["window_end_s"] > value["maximum_result_age_s"] + 1e-9
    ):
        raise ValueError("False monitor availability")
    if value["rebuild_allowed"] and (
        value["operation_mode"] == "RECORDED_LOG"
        or not value["latched"]
        or value["status"] != "UNAVAILABLE_POSITION_AID"
    ):
        raise ValueError("A display recording cannot authorize rebuilding")


class MonitorTimeline:
    """Past events only; never uses the final report to fabricate earlier health."""

    def __init__(
        self, events: list[dict], *, model: str, window_s: float, maximum_result_age_s: float
    ):
        self.times: list[float] = []
        self.states: list[MonitorDisplay] = []
        state = asdict(
            MonitorDisplay(
                model, "WARMUP", 0.0, window_s=window_s, maximum_result_age_s=maximum_result_age_s
            )
        )
        for event in events:
            t = event.get("time_s")
            if (
                type(t) not in (int, float)
                or not math.isfinite(t)
                or t < 0
                or (self.times and t < self.times[-1])
            ):
                raise ValueError("Monitor event timeline must be finite and ordered")
            if event.get("authority") != AUTHORITY or type(event.get("available")) is not bool:
                raise ValueError("Monitor event lacks its explicit authority/availability")
            state.update(observed_time_s=t, status=event["status"], available=event["available"])
            for field in ("record_id", "record_origin_s"):
                if field in event:
                    state[field] = event[field]
            kind = event.get("event")
            if kind == "REBUILD_STARTED":
                state.update(
                    latched=False,
                    has_window=False,
                    window_start_s=0.0,
                    window_end_s=0.0,
                    rebuild_phase="WARMUP",
                    last_rejection="",
                )
            elif kind == "REBUILD_VALIDATED":
                state["rebuild_phase"] = "VALIDATED"
            elif kind == "REBUILD_REJECTED":
                state.update(
                    rebuild_phase="REJECTED",
                    last_rejection=event.get("rejection_reason", "REQUEST_REJECTED"),
                )
            elif kind == "WORKER_CLOSED":
                state["rebuild_block_reason"] = "RECORDING_FINISHED"
            elif str(event["status"]).startswith("UNAVAILABLE_") and kind is None:
                state["latched"] = True
                if state["rebuild_phase"] != "REJECTED":
                    state["rebuild_phase"] = "REQUIRED"
            if kind == "RESULT_ACCEPTED":
                metadata = event["metadata"]
                state.update(
                    has_window=True,
                    window_start_s=metadata["window_start_s"],
                    window_end_s=metadata["window_end_s"],
                )
            snapshot = MonitorDisplay(**state)
            snapshot.payload(t)
            self.times.append(t)
            self.states.append(snapshot)

    def at(self, time_s: float) -> dict | None:
        index = bisect_right(self.times, time_s + 1e-9) - 1
        return self.states[index].payload(time_s) if index >= 0 else None


def load_monitor_timeline(folder: Path) -> tuple[MonitorTimeline | None, str]:
    path = folder / "heading-shadow.jsonl"
    if not path.exists():
        return None, ""
    raw = path.read_bytes()
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    config = manifest["estimated_protocol"]["heading_shadow"]
    timeline = MonitorTimeline(
        [json.loads(line) for line in raw.decode("utf-8").splitlines() if line.strip()],
        model=config["monitor"]["model"],
        window_s=config["monitor"]["window_s"],
        maximum_result_age_s=config["execution"]["maximum_result_age_s"],
    )
    return timeline, hashlib.sha256(raw).hexdigest()
