"""Async identities, causal expiry, bounded backlog and real owned worker failures."""

import copy
import os
import time
from collections import deque

import pytest

from navigation.heading_reference_sensor import HeadingReference, SimulatedHeadingReference
from navigation.heading_shadow_async import MODEL, AsyncHeadingShadow
from tests.unit.test_heading_shadow import raw, settings


def configuration():
    base = settings()
    base["monitor"].update(window_s=0.6, evaluation_period_s=0.2)
    execution = {
        "model": MODEL,
        "maximum_result_age_s": 0.15,
        "worker_timeout_wall_s": 10.0,
        "shutdown_timeout_s": 0.2,
        "worker_fault": None,
    }
    return base, execution


class FakeWorker:
    def __init__(self):
        self.jobs = []
        self.results = deque()
        self.living = True
        self.closed = False

    def submit(self, job):
        self.jobs.append(job)

    def poll(self):
        return self.results.popleft() if self.results else None

    def alive(self):
        return self.living

    def exitcode(self):
        return 23

    def close(self, timeout):
        self.closed = True
        return {"worker_reaped": True, "close_wall_s": 0.0}

    def complete(self, job=None, **changes):
        job = job or self.jobs[-1]
        result = {
            "metadata": copy.deepcopy(job["metadata"]),
            "fit": {"status": "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"},
            "evaluation_wall_s": 0.5,
            "error": None,
            "worker_pid": -1,
        }
        result.update(changes)
        self.results.append(result)


def harness(*, worker=None, clock=None):
    cfg, execution = configuration()
    worker = worker or FakeWorker()
    kwargs = {"worker": worker}
    if clock is not None:
        kwargs["clock"] = clock
    monitor = AsyncHeadingShadow(cfg["monitor"], execution, **kwargs)
    return monitor, SimulatedHeadingReference(cfg["sensor"]), worker


def advance(monitor, sensor, start, end):
    events = []
    for index in range(start, end + 1):
        t = index * 0.005
        fix, _ = sensor.sample(t, 0.0)
        events.extend(monitor.observe(raw(t), fix))
    return events


def test_valid_result_then_expiry_uses_window_end_not_receive_time():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 120)
    assert monitor.status == "PENDING_RESULT" and not monitor.available
    worker.complete()
    events = advance(monitor, sensor, 121, 121)
    assert events[0]["event"] == "RESULT_ACCEPTED" and events[0]["result_age_s"] == pytest.approx(
        0.005
    )
    assert monitor.available
    events = advance(monitor, sensor, 122, 151)
    assert events[-1]["event"] == "CONCLUSION_EXPIRED"
    assert events[-1]["time_s"] == pytest.approx(0.755)
    assert not monitor.available
    monitor.close()


def test_late_result_is_discarded_but_fresh_next_window_can_resume():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 151)
    assert monitor.deadlines_missed == 1
    worker.complete()
    events = advance(monitor, sensor, 152, 152)
    assert events[0]["event"] == "RESULT_DISCARDED_AGE" and monitor.evaluations == 0
    advance(monitor, sensor, 153, 160)
    worker.complete()
    events = advance(monitor, sensor, 161, 161)
    assert events[0]["event"] == "RESULT_ACCEPTED" and monitor.available
    monitor.close()


def test_current_reference_identity_failure_precedes_ready_old_result():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 120)
    worker.complete()
    events = monitor.observe(raw(0.605), HeadingReference(0.605, 0.0, "changed-reference"))
    assert events[0]["status"] == "UNAVAILABLE_REFERENCE_SOURCE"
    assert events[1]["event"] == "RESULT_DISCARDED_SOURCE_INVALID"
    assert monitor.evaluations == 0 and monitor.latched and not monitor.available
    monitor.close()


def test_latest_pending_replaces_older_work_without_unbounded_submissions():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 200)
    assert len(worker.jobs) == 1 and monitor.pending["metadata"]["window_end_s"] == 1.0
    assert monitor.pending_replacements == 1
    worker.complete()
    advance(monitor, sensor, 201, 201)
    assert len(worker.jobs) == 2 and worker.jobs[-1]["metadata"]["window_end_s"] == 1.0
    assert monitor.maximum_inflight_jobs == monitor.maximum_pending_jobs == 1
    monitor.close()


@pytest.mark.parametrize(
    "field,value", [("job_id", 99), ("window_end_s", 0.8), ("reference_epoch", "spoofed")]
)
def test_mismatched_result_metadata_latches_unavailable(field, value):
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 120)
    metadata = copy.deepcopy(worker.jobs[-1]["metadata"])
    metadata[field] = value
    worker.complete(metadata=metadata)
    advance(monitor, sensor, 121, 121)
    assert monitor.status == "UNAVAILABLE_RESULT_IDENTITY" and monitor.evaluations == 0
    monitor.close()


def test_worker_exception_exit_and_wall_timeout_are_isolated():
    for mode in ("error", "exit", "timeout"):
        wall = [0.0]
        monitor, sensor, worker = harness(clock=lambda wall=wall: wall[0])
        advance(monitor, sensor, 0, 120)
        if mode == "error":
            worker.complete(error="failed worker calculation")
        elif mode == "exit":
            worker.living = False
        else:
            wall[0] = 11.0
        advance(monitor, sensor, 121, 121)
        assert (
            monitor.status
            == {
                "error": "UNAVAILABLE_WORKER_ERROR",
                "exit": "UNAVAILABLE_WORKER_EXIT",
                "timeout": "UNAVAILABLE_WORKER_TIMEOUT",
            }[mode]
        )
        assert monitor.latched and not monitor.available
        monitor.close()


def test_close_drops_completed_unaccepted_results_and_pending_work():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 160)
    worker.complete()
    monitor.close()
    assert monitor.evaluations == 0 and monitor.closed and not monitor.available
    assert monitor.pending is None and worker.closed
    assert monitor.observe(raw(0.805), None) == [] and monitor.close() is None


def test_receiver_transport_error_invalidates_old_availability():
    monitor, sensor, worker = harness()
    advance(monitor, sensor, 0, 120)
    worker.complete()
    advance(monitor, sensor, 121, 121)
    assert monitor.available
    worker.receiver_error = "damaged receiver transport"
    advance(monitor, sensor, 122, 122)
    assert monitor.status == "UNAVAILABLE_WORKER_TRANSPORT" and not monitor.available
    monitor.close()


def test_completed_result_cannot_escape_wall_timeout_when_simulation_was_paused():
    wall = [0.0]
    monitor, sensor, worker = harness(clock=lambda: wall[0])
    advance(monitor, sensor, 0, 120)
    worker.complete()
    wall[0] = 11.0
    advance(monitor, sensor, 121, 121)
    assert monitor.status == "UNAVAILABLE_WORKER_TIMEOUT"
    assert monitor.evaluations == 0 and monitor.discarded_results == 1
    monitor.close()


def test_real_spawned_worker_runs_math_in_separate_process():
    cfg, execution = configuration()
    monitor = AsyncHeadingShadow(cfg["monitor"], execution)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    try:
        advance(monitor, sensor, 0, 120)
        deadline = time.monotonic() + 10
        result = None
        while result is None and time.monotonic() < deadline:
            result = monitor.worker.poll()
            if result is None:
                time.sleep(0.01)
        assert result is not None and result["error"] is None
        assert result["worker_pid"] != os.getpid()
        assert result["metadata"] == monitor.running["metadata"]
    finally:
        monitor.close()
    assert monitor.cleanup["worker_reaped"] and monitor.cleanup["receiver_reaped"]


def test_real_delayed_worker_does_not_block_actor_and_shutdown_is_bounded():
    cfg, execution = configuration()
    execution["worker_fault"] = {"kind": "DELAY", "seconds": 30.0}
    monitor = AsyncHeadingShadow(cfg["monitor"], execution)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    try:
        advance(monitor, sensor, 0, 120)
        assert monitor.worker.busy_event.wait(5)
        started = time.monotonic()
        advance(monitor, sensor, 121, 240)
        assert time.monotonic() - started < 3.0
        assert monitor.deadlines_missed >= 1 and monitor.evaluations == 0
    finally:
        monitor.close()
    assert monitor.cleanup["worker_reaped"] and monitor.cleanup["receiver_reaped"]
    assert monitor.cleanup["close_wall_s"] < 2.0


def test_real_worker_crash_only_terminates_the_owned_child():
    cfg, execution = configuration()
    execution["worker_fault"] = {"kind": "CRASH"}
    monitor = AsyncHeadingShadow(cfg["monitor"], execution)
    sensor = SimulatedHeadingReference(cfg["sensor"])
    try:
        advance(monitor, sensor, 0, 120)
        deadline = time.monotonic() + 5
        while monitor.worker.alive() and time.monotonic() < deadline:
            time.sleep(0.01)
        advance(monitor, sensor, 121, 121)
        assert monitor.status == "UNAVAILABLE_WORKER_EXIT" and monitor.latched
    finally:
        monitor.close()
    assert monitor.cleanup["worker_reaped"] and monitor.cleanup["receiver_reaped"]
