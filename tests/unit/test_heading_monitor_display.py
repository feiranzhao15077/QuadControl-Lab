"""Display health is causal, expiry-aware, read-only and record-fenced."""

from dataclasses import asdict, replace

import pytest

from visualization.heading_monitor import (
    AUTHORITY,
    MonitorDisplay,
    MonitorTimeline,
    validate_monitor,
)


def event(t, status, available=False, kind=None, **extra):
    result = {
        "time_s": t,
        "status": status,
        "available": available,
        "authority": AUTHORITY,
        **extra,
    }
    if kind is not None:
        result["event"] = kind
    return result


def timeline():
    old = {"window_start_s": 0.0, "window_end_s": 20.0}
    new = {"window_start_s": 64.0, "window_end_s": 84.0}
    events = [
        event(0.0, "WARMUP", record_id="INITIAL", record_origin_s=0.0),
        event(20.8, "NO_CHANGE_EVIDENCE", True, "RESULT_ACCEPTED", metadata=old),
        event(62.0, "UNAVAILABLE_POSITION_AID"),
        event(
            64.0, "WARMUP", False, "REBUILD_STARTED", record_id="REBUILT_1", record_origin_s=64.0
        ),
        event(84.0, "PENDING_RESULT", False, "WINDOW_SUBMITTED", metadata=new),
        event(84.98, "NO_CHANGE_EVIDENCE", True, "RESULT_ACCEPTED", metadata=new),
        event(84.98, "NO_CHANGE_EVIDENCE", True, "REBUILD_VALIDATED", metadata=new),
    ]
    return MonitorTimeline(events, model="test", window_s=20.0, maximum_result_age_s=4.0)


def test_display_never_uses_a_future_event_or_final_report():
    t = timeline()
    assert t.at(20.7)["status"] == "WARMUP"
    assert t.at(21.0)["available"]
    assert t.at(24.005)["status"] == "UNAVAILABLE_RESULT_AGE"
    assert t.at(63.0)["latched"] and t.at(63.0)["record_id"] == "INITIAL"
    assert t.at(64.0)["record_id"] == "REBUILT_1" and not t.at(64.0)["has_window"]
    assert not t.at(84.9)["available"]
    assert t.at(84.98)["available"] and t.at(84.98)["rebuild_phase"] == "VALIDATED"
    assert not t.at(88.005)["available"]


def test_recorded_monitor_cannot_enable_a_control():
    state = MonitorDisplay(
        "test", "UNAVAILABLE_POSITION_AID", 62.0, latched=True, rebuild_allowed=True
    )
    with pytest.raises(ValueError, match="cannot authorize"):
        state.payload(62.0)
    assert not timeline().at(63.0)["rebuild_allowed"]


@pytest.mark.parametrize(
    "bad", ["future", "latched_available", "cross_record", "nonfinite", "wrong_authority"]
)
def test_invalid_monitor_display_is_rejected(bad):
    state = MonitorDisplay(
        "test",
        "NO_CHANGE_EVIDENCE",
        21.0,
        available=True,
        has_window=True,
        window_start_s=0.0,
        window_end_s=20.0,
    )
    if bad == "future":
        state = replace(state, observed_time_s=22.0)
    elif bad == "latched_available":
        state = replace(state, latched=True)
    elif bad == "cross_record":
        state = replace(state, record_origin_s=5.0)
    elif bad == "nonfinite":
        state = replace(state, window_end_s=float("nan"))
    else:
        state = replace(state, authority="CONTROL")
    with pytest.raises(ValueError):
        validate_monitor(asdict(state), 21.0)


def test_event_order_is_strictly_causal_and_recording_cannot_be_mutated_through_payload():
    t = timeline()
    first = t.at(84.98)
    first["available"] = False
    assert t.at(84.98)["available"]
    with pytest.raises(ValueError, match="ordered"):
        MonitorTimeline(
            [event(2.0, "WARMUP"), event(1.0, "WARMUP")],
            model="test",
            window_s=20.0,
            maximum_result_age_s=4.0,
        )
