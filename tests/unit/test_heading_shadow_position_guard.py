"""Delivered position health precedes result acceptance and cannot auto-recover."""

from dataclasses import replace

import pytest

from navigation.heading_reference_sensor import SimulatedHeadingReference
from navigation.heading_shadow import CORRELATED_POSITION_MODEL, GUARDED_POSITION_MODEL
from navigation.heading_shadow_async import AsyncHeadingShadow
from tests.unit.test_heading_shadow import raw
from tests.unit.test_heading_shadow_async import FakeWorker, advance, configuration


def harness(model=GUARDED_POSITION_MODEL):
    cfg, execution = configuration()
    cfg["monitor"]["model"] = model
    worker = FakeWorker()
    return (
        AsyncHeadingShadow(cfg["monitor"], execution, worker=worker),
        SimulatedHeadingReference(cfg["sensor"]),
        worker,
    )


@pytest.mark.parametrize("accepted_before_loss", [False, True])
def test_missing_scheduled_position_invalidates_before_ready_result_and_never_resurrects(
    accepted_before_loss,
):
    monitor, sensor, worker = harness()
    try:
        advance(monitor, sensor, 0, 120)
        if accepted_before_loss:
            worker.complete()
            advance(monitor, sensor, 121, 121)
            assert monitor.available
            advance(monitor, sensor, 122, 129)
        else:
            advance(monitor, sensor, 121, 129)
            worker.complete()
        fix, _ = sensor.sample(0.65, 0.0)
        events = monitor.observe(replace(raw(0.65), position=None), fix)
        assert events[0]["status"] == "UNAVAILABLE_POSITION_AID"
        assert monitor.latched and not monitor.available
        assert not any(e.get("event") == "RESULT_ACCEPTED" for e in events)
        advance(monitor, sensor, 131, 160)
        assert (
            monitor.latched
            and not monitor.available
            and monitor.status == "UNAVAILABLE_POSITION_AID"
        )
    finally:
        monitor.close()


@pytest.mark.parametrize("fault", ["stale", "future", "wrong_source"])
def test_invalid_delivered_position_rejected_immediately(fault):
    monitor, sensor, _ = harness()
    try:
        advance(monitor, sensor, 0, 129)
        p = raw(0.65)
        position = (
            replace(p.position, time_s=0.6 if fault == "stale" else 0.7)
            if fault != "wrong_source"
            else replace(p.position, source="OTHER_POSITION")
        )
        fix, _ = sensor.sample(0.65, 0.0)
        events = monitor.observe(replace(p, position=position), fix)
        assert events[0]["status"] == "UNAVAILABLE_POSITION_TIMESTAMP_OR_SOURCE"
        assert monitor.latched and monitor.evaluations == 0
    finally:
        monitor.close()


@pytest.mark.parametrize("model", [CORRELATED_POSITION_MODEL, GUARDED_POSITION_MODEL])
def test_only_explicit_guard_changes_missing_position_behavior(model):
    monitor, sensor, _ = harness(model)
    try:
        advance(monitor, sensor, 0, 9)
        assert not monitor.latched  # Ordinary non-aiding IMU packets are valid.
        fix, _ = sensor.sample(0.05, 0.0)
        monitor.observe(replace(raw(0.05), position=None), fix)
        assert monitor.latched == (model == GUARDED_POSITION_MODEL)
    finally:
        monitor.close()
