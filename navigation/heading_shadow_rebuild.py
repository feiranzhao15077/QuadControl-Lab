"""Explicit, bounded, sensor-fenced monitor rebuilding; no control/certificate action."""

import copy
import math
from dataclasses import replace

import numpy as np

from navigation.heading_reference_sensor import SOURCE, HeadingReference
from navigation.heading_shadow import REBUILD_POSITION_MODEL
from navigation.heading_shadow_async import AsyncHeadingShadow
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL


def validate_rebuild_requests(requests):
    if not isinstance(requests, list) or len(requests) > 1:
        raise ValueError("At most one explicit rebuild request is allowed")
    for r in requests:
        if not isinstance(r, dict) or set(r) != {"time_s", "record_id", "reason"}:
            raise ValueError("Rebuild request needs time, new record ID and reason")
        if (
            type(r["time_s"]) not in (int, float)
            or not math.isfinite(r["time_s"])
            or r["time_s"] <= 0
        ):
            raise ValueError("Invalid rebuild request time")
        if (
            not isinstance(r["record_id"], str)
            or not r["record_id"].strip()
            or len(r["record_id"]) > 64
            or r["record_id"] == "INITIAL"
        ):
            raise ValueError("Rebuild requires a distinct bounded record identity")
        if not isinstance(r["reason"], str) or not r["reason"].strip() or len(r["reason"]) > 256:
            raise ValueError("Rebuild requires a bounded explicit reason")


class RebuildableHeadingShadow(AsyncHeadingShadow):
    def __init__(self, config, execution, **kwargs):
        if config["model"] != REBUILD_POSITION_MODEL or execution["model"] != NUMERIC_ONLY_MODEL:
            raise ValueError("Rebuilding requires V5 and numeric-only owned execution")
        super().__init__(config, execution, **kwargs)
        self.record_id = "INITIAL"
        self.rebuild_history = []
        self.rebuild_rejections = 0
        self.first_after_rebuild = False
        self.rebuild_verification = None

    def record_identity_fields(self):
        return {"record_id": self.record_id, "record_origin_s": self.record_origin_s}

    def event(self, *args, **kwargs):
        return {**super().event(*args, **kwargs), **self.record_identity_fields()}

    def request_rebuild(self, request, packet, reference, *, primary_status):
        """Called explicitly before observing this boundary packet; never waits/spawns."""
        t = packet.imu.time_s

        def deny(reason, **extra):
            self.rebuild_rejections += 1
            return self.event(t, "REBUILD_REJECTED", rejection_reason=reason, **extra)

        try:
            validate_rebuild_requests([request])
        except ValueError as error:
            return deny(str(error))
        if self.closed:
            return deny("MONITOR_CLOSED")
        if self.rebuild_history:
            return deny("REBUILD_BUDGET_EXHAUSTED")
        if not self.latched or self.last_failure["status"] != "UNAVAILABLE_POSITION_AID":
            return deny("NOT_A_REBUILDABLE_POSITION_LOSS")
        if primary_status != "READY":
            return deny("PRIMARY_NOT_READY")
        if (
            abs(request["time_s"] - t) > 1e-9
            or abs(t - self.current_time - self.config["imu_period_s"]) > 1e-9
        ):
            return deny("REQUEST_NOT_AT_NEXT_OBSERVED_BOUNDARY")
        if packet.position is None or packet.heading is None or reference is None:
            return deny("COMPLETE_CURRENT_AIDS_REQUIRED")
        if (
            packet.position.source != "SIMULATED_POSITION_FIX"
            or packet.position.time_s != t
            or packet.heading.source != "SIMULATED_HEADING_FIX"
            or packet.heading.time_s != t
            or packet.heading.sensor_epoch != self.config["primary_epoch"]
            or not isinstance(reference, HeadingReference)
            or reference.source != SOURCE
            or reference.time_s != t
            or reference.sensor_epoch != self.config["reference_epoch"]
        ):
            return deny("CURRENT_SOURCE_OR_EPOCH_MISMATCH")
        if (
            abs(packet.integrated_dt_s - self.config["imu_period_s"]) > 1e-9
            or packet.delta_velocity_body_mps is None
            or packet.delta_angle_body_rad is None
            or not np.isfinite(
                [
                    t,
                    reference.yaw_rad,
                    packet.heading.yaw_rad,
                    *packet.position.position_enu_m,
                    *packet.delta_velocity_body_mps,
                    *packet.delta_angle_body_rad,
                ]
            ).all()
        ):
            return deny("COMPLETE_FINITE_INTERVAL_REQUIRED")
        if (
            self.running is not None
            or self.pending is not None
            or not self.worker.alive()
            or getattr(self.worker, "receiver_error", None)
        ):
            return deny("OWNED_WORKER_NOT_IDLE_AND_HEALTHY")
        old_result = self.worker.poll()
        if old_result is not None:
            self.discarded_results += 1
            return deny("OWNED_WORKER_NOT_DRAINED", discarded_metadata=old_result.get("metadata"))
        previous = self.record_id
        cleared = self.buffered_samples_count()
        self.numeric_window.clear()
        self.samples.clear()
        self.references.clear()
        self.last_time = self.last_reference_time = None
        self.record_id, self.record_origin_s = request["record_id"], t
        self.next_evaluation = t + self.config["window_s"]
        self.generation += 1
        self.available, self.latched, self.status = False, False, "WARMUP"
        self.accepted_metadata = self.last_fit = None
        self.first_after_rebuild = True
        self.rebuild_history.append(
            {
                **copy.deepcopy(request),
                "generation": self.generation,
                "previous_record_id": previous,
                "cleared_samples": cleared,
            }
        )
        return self.event(
            t,
            "REBUILD_STARTED",
            previous_record_id=previous,
            cleared_samples=cleared,
            generation=self.generation,
            request=copy.deepcopy(request),
        )

    def observe(self, packet, reference):
        if self.closed:
            return []
        if self.first_after_rebuild:
            self.first_after_rebuild = False
            if packet.imu.time_s != self.record_origin_s:
                failure = self.fail(
                    packet.imu.time_s,
                    "UNAVAILABLE_REBUILD_TIMELINE",
                    "New record first packet skipped",
                )
                return [failure] if failure else []
            # Only this sidecar clone discards the interval crossing the record fence.
            packet = replace(
                packet, integrated_dt_s=0.0, delta_velocity_body_mps=None, delta_angle_body_rad=None
            )
        return self._annotate_events(super().observe(packet, reference))

    def poll_current(self, time_s):
        return self._annotate_events(super().poll_current(time_s))

    def _annotate_events(self, events):
        events = [{**event, **self.record_identity_fields()} for event in events]
        if self.rebuild_history and self.rebuild_verification is None:
            for event in events[:]:
                if event.get("event") == "RESULT_ACCEPTED" and event["available"]:
                    self.rebuild_verification = {
                        "time_s": event["time_s"],
                        "metadata": copy.deepcopy(event["metadata"]),
                        "scope": "FRESH_LOCAL_MONITOR_WINDOW_NOT_FLIGHT_CERTIFICATE",
                    }
                    events.append(
                        self.event(event["time_s"], "REBUILD_VALIDATED", event["metadata"])
                    )
                    break
        return events

    def report(self):
        return {
            **super().report(),
            **self.record_identity_fields(),
            "rebuild_history": copy.deepcopy(self.rebuild_history),
            "rebuild_rejections": self.rebuild_rejections,
            "rebuild_verification": copy.deepcopy(self.rebuild_verification),
        }
