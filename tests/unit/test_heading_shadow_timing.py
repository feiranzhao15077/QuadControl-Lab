"""Profiling must not retain a measured sensor or observer through its own method."""

import weakref

import pytest

from tools.heading_shadow_timing import GCTimings, NumericTimings, TimedWeakCall


@pytest.mark.parametrize("stage", ["observer", "reference_sample"])
def test_weak_instrumentation_preserves_call_and_releases_method_owner(stage):
    class Owner:
        def calculate(self, value):
            return value * 2

    calls = []

    def measured(name, function, *args):
        calls.append(name)
        return function(*args)

    owner = Owner()
    reference = weakref.ref(owner)
    owner.calculate = TimedWeakCall(measured, stage, owner.calculate)
    wrapper = owner.calculate
    assert wrapper(3) == 6 and calls == [stage]
    del owner
    assert reference() is None
    with pytest.raises(RuntimeError, match="released"):
        wrapper(3)


def test_numeric_capture_exact_summary_and_stable_top_and_bounded_capacity():
    capture = NumericTimings(4)
    for stage, elapsed, cpu in (
        ("complete_callback", 3_000_000, 2_000_000),
        ("observer", 8_000_000, 4_000_000),
        ("complete_callback", 1_000_000, 500_000),
        ("complete_callback", 3_000_000, 1_000_000),
    ):
        capture.time_s = float(capture.count)
        capture.record(stage, 100, elapsed, cpu)
    summary = capture.summary()
    assert summary["complete_callback"] == {
        "count": 3,
        "p50_ms": 3.0,
        "p99_ms": 3.0,
        "maximum_ms": 3.0,
        "maximum_cpu_ms": 2.0,
    }
    assert [r["time_s"] for r in capture.top_callbacks()] == [0.0, 3.0, 2.0]
    assert summary["observer"]["maximum_ms"] == 8.0
    with pytest.raises(RuntimeError, match="capacity exceeded"):
        capture.record("observer", 100, 1, 1)
    assert capture.count == len(capture.data) == 4


def test_numeric_capture_keeps_function_result_and_exception():
    capture = NumericTimings(2)
    assert capture.call("observer", lambda value: value * 2, 3) == 6

    def fail():
        raise ValueError("original error")

    with pytest.raises(ValueError, match="original error"):
        capture.call("observer", fail)
    assert capture.summary()["observer"]["count"] == 2


def test_gc_capture_bounded_intervals_and_overflow(monkeypatch):
    ticks = iter((10, 30, 40))
    monkeypatch.setattr("tools.heading_shadow_timing.time.perf_counter_ns", lambda: next(ticks))
    capture = GCTimings(1)
    capture.callback("start", {"generation": 2})
    capture.callback("stop", {"generation": 2, "collected": 9})
    assert capture.intervals() == [
        {"started_ns": 10, "ended_ns": 30, "generation": 2, "collected": 9, "duration_ms": 2e-5}
    ]
    capture.callback("start", {"generation": 0})
    capture.callback("stop", {"generation": 0, "collected": 0})
    assert capture.overflow and capture.count == 1
