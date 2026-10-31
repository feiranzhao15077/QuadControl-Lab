"""Causal async shadow results: one running, one latest pending, no actor waits."""

import copy
import math
import os
from time import perf_counter

import numpy as np

from navigation.heading_shadow import HeadingShadow
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL, PACKED_MODEL, NumericWindow
from navigation.heading_shadow_worker import ProcessWorker

MODEL = "ASYNC_HEADING_SHADOW_V1"
AUTHORITY = "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION"


def validate_execution(config):
    if set(config) != {
        "model",
        "maximum_result_age_s",
        "worker_timeout_wall_s",
        "shutdown_timeout_s",
        "worker_fault",
    } or config["model"] not in (MODEL, PACKED_MODEL, NUMERIC_ONLY_MODEL):
        raise ValueError("Unknown async shadow execution fields")
    for name in ("maximum_result_age_s", "worker_timeout_wall_s", "shutdown_timeout_s"):
        if (
            type(config[name]) not in (int, float)
            or not math.isfinite(config[name])
            or config[name] <= 0
        ):
            raise ValueError("Invalid async shadow timeout")
    if config["shutdown_timeout_s"] > 1:
        raise ValueError("Shadow shutdown must remain bounded to at most three one-second joins")
    fault = config["worker_fault"]
    if fault is not None:
        if not isinstance(fault, dict) or fault.get("kind") not in {"DELAY", "CRASH"}:
            raise ValueError("Invalid worker fault injection")
        if fault["kind"] == "CRASH" and set(fault) != {"kind"}:
            raise ValueError("Invalid crash injection fields")
        if fault["kind"] == "DELAY" and (
            set(fault) != {"kind", "seconds"}
            or type(fault["seconds"]) not in (int, float)
            or not math.isfinite(fault["seconds"])
            or not 0 < fault["seconds"] <= 60
        ):
            raise ValueError("Invalid delay injection")


class AsyncHeadingShadow(HeadingShadow):
    def __init__(self, config, execution, *, worker=None, clock=perf_counter):
        validate_execution(execution)
        super().__init__(config)
        self.execution = copy.deepcopy(execution)
        self.numeric_window = None
        self.numeric_only = execution["model"] == NUMERIC_ONLY_MODEL
        if execution["model"] in (PACKED_MODEL, NUMERIC_ONLY_MODEL):
            intervals = config["window_s"] / config["imu_period_s"]
            if abs(intervals - round(intervals)) > 1e-8:
                raise ValueError("Packed ring must align with raw IMU intervals")
            self.numeric_window = NumericWindow(round(intervals) + 1)
        self.clock = clock
        self.worker = worker if worker is not None else ProcessWorker(self.config, self.execution)
        self.running = self.pending = self.accepted_metadata = None
        self.started_wall = None
        self.generation = self.next_job = 0
        self.submissions = self.dispatches = self.pending_replacements = 0
        self.completed = self.discarded_results = self.deadlines_missed = (
            self.expired_conclusions
        ) = 0
        self.maximum_pending_jobs = self.maximum_inflight_jobs = 0
        self.maximum_callback_wall_s = 0.0
        self.current_time = 0.0
        self.closed = False
        self.cleanup = None
        self.cancelled_at_close = None

    def event(self, t, kind, metadata=None, **fields):
        return {
            "time_s": t,
            "event": kind,
            "status": self.status,
            "available": self.available,
            "metadata": metadata,
            "authority": AUTHORITY,
            **fields,
        }

    def fail(self, t, status, reason):
        was_latched = self.latched
        result = super().fail(t, status, reason)
        if not was_latched:
            self.generation += 1
            self.pending = None
        return result

    def evaluate_window(self, t, start, samples, references):
        self.next_job += 1
        metadata = {
            "actor_pid": os.getpid(),
            "job_id": self.next_job,
            "generation": self.generation,
            "window_start_s": start,
            "window_end_s": t,
            "primary_epoch": self.config["primary_epoch"],
            "reference_epoch": self.config["reference_epoch"],
            **self.record_identity_fields(),
        }
        job = {"metadata": metadata, "samples": samples, "references": references}
        if self.numeric_window is not None:
            packed = self.numeric_window.snapshot()
            if self.numeric_only:
                expected = round(self.config["window_s"] / self.config["imu_period_s"]) + 1
                valid = (
                    len(packed) == expected
                    and abs(packed[0, 0] - start) < 1e-9
                    and abs(packed[-1, 0] - t) < 1e-9
                )
            else:
                valid = not (
                    len(packed) != len(samples)
                    or packed[0, 0] != samples[0].time_s
                    or packed[-1, 0] != samples[-1].time_s
                )
            if not valid:
                raise ValueError("Numeric ring and raw window diverged")
            packed_references = np.asarray(references, dtype=np.float64).reshape(-1, 2)
            packed_references.setflags(write=False)
            job = {
                "metadata": metadata,
                "packed_samples": packed,
                "packed_references": packed_references,
            }
        self.submissions += 1
        if not self.available:
            self.status = "PENDING_RESULT"
        if self.running is None:
            self.dispatch(job)
            return self.event(t, "WINDOW_SUBMITTED", metadata)
        replaced = self.pending["metadata"] if self.pending else None
        if replaced:
            self.pending_replacements += 1
        self.pending = job
        self.maximum_pending_jobs = 1
        return self.event(t, "WINDOW_PENDING_LATEST", metadata, replaced=replaced)

    def record_identity_fields(self):
        return {}

    def record_sample(self, sample):
        super().record_sample(sample)
        if self.numeric_window is not None:
            self.numeric_window.append(sample)

    def record_packet(self, packet):
        if self.numeric_only:
            self.numeric_window.append_packet(packet)
        else:
            super().record_packet(packet)

    def buffered_samples_count(self):
        return self.numeric_window.count if self.numeric_only else super().buffered_samples_count()

    def dispatch(self, job):
        self.worker.submit(job)
        self.running = {"metadata": job["metadata"], "deadline_reported": False}
        self.started_wall = self.clock()
        self.dispatches += 1
        self.maximum_inflight_jobs = 1

    def observe(self, packet, reference):
        if self.closed:
            return []
        started = self.clock()
        self.current_time = packet.imu.time_s
        events = []
        try:
            # Current source health always takes precedence over an old result.
            collected = super().observe(packet, reference)
            if collected is not None:
                events.append(collected)
            events.extend(self.poll_current(self.current_time))
        except Exception as error:
            failure = self.fail(self.current_time, "UNAVAILABLE_ASYNC_ERROR", repr(error))
            if failure:
                events.append(failure)
        self.maximum_callback_wall_s = max(self.maximum_callback_wall_s, self.clock() - started)
        return events

    def poll_current(self, t):
        """Never waits; revalidate sources, window identity and age at acceptance."""
        events = []
        result = self.worker.poll()
        if result is not None:
            self.completed += 1
            expected = self.running["metadata"] if self.running else None
            if expected is None or result.get("metadata") != expected:
                self.discarded_results += 1
                failure = self.fail(
                    t, "UNAVAILABLE_RESULT_IDENTITY", "Unexpected worker/window identity"
                )
                if failure:
                    events.append(failure)
            elif self.latched or expected["generation"] != self.generation:
                self.discarded_results += 1
                events.append(self.event(t, "RESULT_DISCARDED_SOURCE_INVALID", expected))
            elif self.clock() - self.started_wall > self.execution["worker_timeout_wall_s"]:
                self.discarded_results += 1
                failure = self.fail(
                    t,
                    "UNAVAILABLE_WORKER_TIMEOUT",
                    "Completed result exceeded its dispatch wall-time budget",
                )
                if failure:
                    events.append(failure)
            elif (
                t < expected["window_end_s"] - 1e-9
                or t - expected["window_end_s"] > self.execution["maximum_result_age_s"] + 1e-9
            ):
                self.discarded_results += 1
                if not self.available:
                    self.status = "UNAVAILABLE_RESULT_AGE"
                events.append(self.event(t, "RESULT_DISCARDED_AGE", expected))
            elif result.get("error") is not None:
                self.discarded_results += 1
                failure = self.fail(t, "UNAVAILABLE_WORKER_ERROR", result["error"])
                if failure:
                    events.append(failure)
            else:
                accepted = super().accept_window(
                    t, expected["window_start_s"], result["fit"], result["evaluation_wall_s"]
                )
                accepted.update(
                    event="RESULT_ACCEPTED",
                    metadata=expected,
                    result_age_s=t - expected["window_end_s"],
                    worker_pid=result.get("worker_pid"),
                )
                self.accepted_metadata = expected
                events.append(accepted)
            self.running = None
            self.started_wall = None
        if not self.latched and getattr(self.worker, "receiver_error", None):
            failure = self.fail(t, "UNAVAILABLE_WORKER_TRANSPORT", self.worker.receiver_error)
            if failure:
                events.append(failure)
        if not self.latched and not self.worker.alive():
            failure = self.fail(
                t, "UNAVAILABLE_WORKER_EXIT", f"Owned worker exited: {self.worker.exitcode()}"
            )
            if failure:
                events.append(failure)
        if not self.latched and self.running is not None:
            metadata = self.running["metadata"]
            if self.clock() - self.started_wall > self.execution["worker_timeout_wall_s"]:
                failure = self.fail(
                    t, "UNAVAILABLE_WORKER_TIMEOUT", "Shadow worker exceeded wall-time budget"
                )
                if failure:
                    events.append(failure)
            elif (
                t - metadata["window_end_s"] > self.execution["maximum_result_age_s"] + 1e-9
                and not self.running["deadline_reported"]
            ):
                self.running["deadline_reported"] = True
                self.deadlines_missed += 1
                if not self.available:
                    self.status = "UNAVAILABLE_RESULT_AGE"
                events.append(self.event(t, "WINDOW_RESULT_DEADLINE", metadata))
        if (
            self.available
            and self.accepted_metadata is not None
            and t - self.accepted_metadata["window_end_s"]
            > self.execution["maximum_result_age_s"] + 1e-9
        ):
            self.available = False
            if not self.latched:
                self.status = "UNAVAILABLE_RESULT_AGE"
            self.expired_conclusions += 1
            events.append(self.event(t, "CONCLUSION_EXPIRED", self.accepted_metadata))
        if not self.latched and self.running is None and self.pending is not None:
            job, self.pending = self.pending, None
            if t - job["metadata"]["window_end_s"] > self.execution["maximum_result_age_s"] + 1e-9:
                self.deadlines_missed += 1
                events.append(self.event(t, "PENDING_WINDOW_EXPIRED", job["metadata"]))
            else:
                self.dispatch(job)
                events.append(self.event(t, "LATEST_WINDOW_DISPATCHED", job["metadata"]))
        return events

    def close(self):
        if self.closed:
            return None
        self.last_sim_status, self.last_sim_available = self.status, self.available
        self.closed, self.available = True, False
        self.generation += 1
        self.cancelled_at_close = {
            "running": self.running["metadata"] if self.running else None,
            "pending": self.pending["metadata"] if self.pending else None,
        }
        self.running = None
        self.pending = None
        self.cleanup = self.worker.close(self.execution["shutdown_timeout_s"])
        if not self.latched:
            self.status = "STOPPED"
        return self.event(self.current_time, "WORKER_CLOSED", cleanup=self.cleanup)

    def report(self):
        return {
            **super().report(),
            "execution_model": self.execution["model"],
            "numeric_ring_capacity": len(self.numeric_window.data)
            if self.numeric_window is not None
            else 0,
            "retained_python_sensor_samples": len(self.samples),
            "generation": self.generation,
            "submissions": self.submissions,
            "dispatches": self.dispatches,
            "completed": self.completed,
            "discarded_results": self.discarded_results,
            "deadlines_missed": self.deadlines_missed,
            "expired_conclusions": self.expired_conclusions,
            "pending_replacements": self.pending_replacements,
            "maximum_pending_jobs": self.maximum_pending_jobs,
            "maximum_inflight_jobs": self.maximum_inflight_jobs,
            "maximum_callback_wall_s": self.maximum_callback_wall_s,
            "accepted_metadata": self.accepted_metadata,
            "closed": self.closed,
            "owned_worker_pid": getattr(self.worker, "pid", None),
            "cleanup": self.cleanup,
            "cancelled_at_close": self.cancelled_at_close,
            "last_sim_status": getattr(self, "last_sim_status", self.status),
            "last_sim_available": getattr(self, "last_sim_available", self.available),
        }
