"""Observation-only mission FSM and continuous reference stop; no plant owner."""

import math
import time
from dataclasses import dataclass, replace
from typing import ClassVar

import numpy as np

from controllers.reference import PositionReference
from navigation.online import NavigationRejected
from navigation.reference import Segment
from navigation.takeoff import startup_duration


class MissionTerminated(RuntimeError):
    pass


@dataclass
class StopSegment:
    start_s: float
    duration_s: float
    points: np.ndarray
    phase: str = "NAVIGATE"

    @classmethod
    def from_reference(cls, t, duration, reference):
        p = reference.position_ref_world_m
        v = reference.velocity_ref_world_mps
        a = reference.acceleration_ref_world_mps2
        end = p + duration * v / 2 + duration**2 * a / 12
        return cls(
            t,
            duration,
            np.array(
                [
                    p,
                    p + duration * v / 5,
                    p + 2 * duration * v / 5 + duration**2 * a / 20,
                    end,
                    end,
                    end,
                ]
            ),
        )

    @property
    def start_m(self):
        return self.points[0]

    @property
    def end_m(self):
        return self.points[-1]

    @property
    def end_s(self):
        return self.start_s + self.duration_s

    def _derivative(self, t, order):
        u = float(np.clip((t - self.start_s) / self.duration_s, 0, 1))
        points = self.points
        for degree in range(5, 5 - order, -1):
            points = degree * np.diff(points, axis=0) / self.duration_s
        degree = 5 - order
        weights = [math.comb(degree, i) * u**i * (1 - u) ** (degree - i) for i in range(degree + 1)]
        return np.array(weights) @ points

    def evaluate(self, t):
        return PositionReference(
            position_ref_world_m=self._derivative(t, 0),
            yaw_ref_rad=0.0,
            velocity_ref_world_mps=self._derivative(t, 1),
            acceleration_ref_world_mps2=self._derivative(t, 2),
        )

    def jerk(self, t):
        return float(np.linalg.norm(self._derivative(t, 3)))

    def inside_certificate(self, start, end):
        delta = end - start
        squared = float(delta @ delta)
        if squared < 1e-20:
            return bool(np.max(np.linalg.norm(self.points - start, axis=1)) < 1e-9)
        u = (self.points - start) @ delta / squared
        residual = self.points - start - u[:, None] * delta
        return bool(
            np.all(u >= -1e-9)
            and np.all(u <= 1 + 1e-9)
            and np.max(np.linalg.norm(residual, axis=1)) < 1e-9
        )


class MissionReference:
    def __init__(self, coordinator):
        self.owner = coordinator
        self.time = coordinator.nav.plan.time
        self.arrivals = coordinator.nav.plan.arrivals

    def at(self, t):
        c = self.owner
        if c.segment is None:
            return c.nav.plan.at(t)
        segment = c.hold if t >= c.segment.end_s - 1e-10 else c.segment
        return segment, segment.evaluate(t)


class MissionCoordinator:
    ALLOWED: ClassVar[dict[str, set[str]]] = {
        "READY": {"TAKEOFF", "FAILED"},
        "TAKEOFF": {"HOVER", "FAILED"},
        "HOVER": {"REPLAN", "LAND", "FAILED"},
        "REPLAN": {"NAVIGATE", "HOVER", "FAILED"},
        "NAVIGATE": {"HOVER", "FAILED"},
        "LAND": {"COMPLETED", "FAILED"},
        "COMPLETED": set(),
        "FAILED": set(),
    }

    def __init__(self, navigator, settings, initial, ground_target, fault=None):
        self.nav, self.settings, self.fault_case = navigator, settings, fault
        self.source = navigator.source
        self.state, self.entered = "READY", 0.0
        self.event = lambda item: None
        self.transitions = []
        self.failure = None
        self.last_lease = None
        self.lease_sequence = -1
        self.cruising = False
        self.first_navigation_at = None
        self.settled = 0.0
        self.ground_target = ground_target
        self.segment = self.hold = Segment(
            0.0, navigator.plan.time, initial.copy(), initial.copy(), "READY"
        )
        self.reference = MissionReference(self)
        self.last_certificate = (initial.copy(), initial.copy())
        self.corridors = []
        self.last_accepted = None
        self.takeoff_startup_s = startup_duration(settings.get("takeoff_startup"))

    @property
    def done(self):
        return self.state in {"FAILED", "COMPLETED"}

    def transition(self, new, t, reason):
        if new == self.state:
            return
        if new not in self.ALLOWED[self.state]:
            raise RuntimeError(f"Illegal mission transition {self.state} -> {new}")
        event = {
            "kind": "mission_transition",
            "time_s": t,
            "from": self.state,
            "to": new,
            "reason": reason,
        }
        self.transitions.append(event)
        self.event(event)
        self.state, self.entered = new, t

    def receive_lease(self, step, sequence, timestamp_s, source):
        if (
            source != "SIMULATED_MISSION_COMMAND_SESSION"
            or sequence <= self.lease_sequence
            or abs(timestamp_s - step.time_s) > 1e-10
        ):
            raise MissionTerminated("COMMAND_PACKET_REJECTED")
        self.last_lease, self.lease_sequence = timestamp_s, sequence
        self.event(
            {
                "kind": "mission_command_heartbeat",
                "time_s": step.time_s,
                "sequence": sequence,
                "source": source,
            }
        )

    def trigger(self, step):
        return (
            self.first_navigation_at is not None
            and step.time_s
            >= self.first_navigation_at + self.settings["fault_trigger"]["elapsed_s"] - 1e-10
        )

    def terminate(self, step, reason, context=None):
        if self.failure is None:
            self.failure = {
                "reason": reason,
                "time_s": step.time_s,
                "step_index": step.step_index,
                "policy": "TERMINATE_BEFORE_NEXT_COMMIT",
                "context": context or {},
                "last_accepted": self.last_accepted,
            }
            self.event({"kind": "mission_fault", **self.failure})
        self.transition("FAILED", step.time_s, reason)
        raise MissionTerminated(reason)

    def begin_stop(self, step, state, reason):
        _, reference = self.reference.at(step.time_s)
        stop = StopSegment.from_reference(step.time_s, self.settings["stop_duration_s"], reference)
        if self.state not in {"NAVIGATE", "REPLAN", "HOVER"} or not stop.inside_certificate(
            *self.last_certificate
        ):
            self.terminate(step, reason + ": STOP_OUTSIDE_PRIOR_CERTIFICATE")
        self.failure = {
            "reason": reason,
            "time_s": step.time_s,
            "step_index": step.step_index,
            "policy": "CERTIFIED_STOP_HOVER_THEN_TERMINATE",
            "position_used_enu_m": state.position_world_m.tolist(),
            "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
            "source": self.source,
            "stop_control_points_enu_m": stop.points.tolist(),
            "certificate_start_enu_m": self.last_certificate[0].tolist(),
            "certificate_end_enu_m": self.last_certificate[1].tolist(),
        }
        self.event({"kind": "mission_fault", **self.failure})
        self.nav.pending = None
        self.segment = stop
        self.hold = Segment(
            stop.end_s, self.reference.time, stop.end_m.copy(), stop.end_m.copy(), "HOVER"
        )
        self.settled = 0.0
        self.transition("HOVER", step.time_s, "BRAKING_INSIDE_PRIOR_CERTIFICATE")

    def _certify(self, step, start, end, kind, *, prior_wall_s=0.0):
        began = time.perf_counter()
        ok, nodes = self.nav.map.certify(
            start, end, self.nav.settings["certificate_subdivision_depth"]
        )
        elapsed = prior_wall_s + time.perf_counter() - began
        item = {
            "kind": "mission_corridor",
            "time_s": step.time_s,
            "phase": kind,
            "start_enu_m": start.tolist(),
            "end_enu_m": end.tolist(),
            "accepted": ok,
            "nodes": nodes,
            "wall_s": elapsed,
            "frame_sequences": [v.packet.sequence for v in self.nav.map.evidence_views],
            "source": self.source,
            "known_support_plane_exception": True,
        }
        self.corridors.append(item)
        self.event(item)
        if not ok or elapsed > self.nav.protocol["planner"]["timeout_s"]:
            self.terminate(step, kind + "_CORRIDOR_UNCERTIFIED")
        self.last_certificate = (start.copy(), end.copy())

    def _move(self, step, target, phase):
        _, reference = self.reference.at(step.time_s)
        start = reference.position_ref_world_m
        # Reuse the frozen rest-to-rest timing law, including acceleration/jerk limits.
        temporary = self.nav.plan
        old_hold = temporary.hold
        temporary.hold = Segment(0.0, 1.0, start.copy(), start.copy(), "HOVER")
        delay = self.takeoff_startup_s if phase == "TAKEOFF" else 0.0
        temporary.commit(step.time_s + delay, target)
        self.segment = replace(temporary.current, phase=phase)
        self.hold = Segment(
            self.segment.end_s, self.reference.time, np.array(target), np.array(target), phase
        )
        temporary.hold = old_hold
        self.transition(phase, step.time_s, "CERTIFIED_VERTICAL_CORRIDOR")
        if delay:
            self.event(
                {
                    "kind": "takeoff_startup",
                    "time_s": step.time_s,
                    "climb_start_s": self.segment.start_s,
                    "settings": self.settings["takeoff_startup"],
                    "position_integrators": "NOT_STEPPED_UNTIL_CLIMB",
                    "thrust_owner": "STARTUP_SCHEDULE_THEN_POSITION_CONTROLLER",
                }
            )

    def control(self, step, state, source):
        if source != self.source:
            self.terminate(step, "LOCALIZATION_SOURCE_REJECTED")
        self.last_accepted = {
            "timestamp_s": step.time_s,
            "source": source,
            "position_enu_m": state.position_world_m.tolist(),
            "velocity_enu_mps": state.velocity_world_mps.tolist(),
        }
        if self.failure:
            reference = self.hold.evaluate(step.time_s)
            settled = (
                step.time_s >= self.segment.end_s
                and np.linalg.norm(state.velocity_world_mps) <= self.settings["stop_speed_mps"]
                and np.linalg.norm(state.position_world_m - reference.position_ref_world_m)
                <= self.nav.settings["settled_error_m"]
            )
            self.settled = self.settled + 0.01 if settled else 0.0
            if (
                step.time_s >= self.segment.end_s + self.settings["stop_hold_s"] - 1e-10
                and self.settled >= self.settings["stop_dwell_s"]
            ):
                self.failure["hover_verified_at_s"] = step.time_s
                self.transition("FAILED", step.time_s, self.failure["reason"])
            elif step.time_s - self.failure["time_s"] > self.settings["stop_deadline_s"] + 3.0:
                self.terminate(step, "FAULT_STOP_SETTLE_TIMEOUT")
            return
        try:
            if (
                self.last_lease is None
                or step.time_s - self.last_lease > self.settings["command_timeout_s"] + 1e-10
            ):
                raise NavigationRejected("COMMAND_LEASE_EXPIRED")
            if not self.cruising or self.state == "LAND":
                self.nav.ingest(step, state, source)
            if self.state == "READY":
                if step.time_s < self.settings["ready_s"] - 1e-10:
                    return
                began = (
                    time.perf_counter() if getattr(self.nav.map, "bootstrap_model", None) else None
                )
                bootstrap_ok = self.nav.map.bootstrap(self.nav.settings)
                bootstrap_wall = time.perf_counter() - began if began is not None else 0.0
                proof = getattr(self.nav.map, "bootstrap_proof", None)
                if proof is not None and proof != getattr(self, "last_bootstrap_proof", None):
                    self.last_bootstrap_proof = dict(proof)
                    self.event(
                        {
                            "kind": "bootstrap_certificate",
                            "time_s": step.time_s,
                            "source": self.source,
                            "wall_s": bootstrap_wall,
                            **proof,
                        }
                    )
                if proof is not None and bootstrap_wall > self.nav.protocol["planner"]["timeout_s"]:
                    self.terminate(step, "BOOTSTRAP_PROOF_TIMEOUT")
                if not bootstrap_ok:
                    if step.time_s > self.settings["maximum_takeoff_wait_s"]:
                        self.terminate(step, "TAKEOFF_BOOTSTRAP_UNCERTIFIED")
                    return
                start, target = self.segment.start_m, self.nav.plan.current.start_m
                self._certify(step, start, target, "TAKEOFF", prior_wall_s=bootstrap_wall)
                self.nav.bootstrap_done = True
                self._move(step, target, "TAKEOFF")
                return
            if self.state == "TAKEOFF":
                if step.time_s >= self.segment.end_s - 1e-10:
                    point = self.segment.end_m.copy()
                    self.nav.map.spheres.append((point, self.nav.map.radius))
                    self.nav.plan.current = self.nav.plan.hold = Segment(
                        step.time_s, self.reference.time, point.copy(), point.copy(), "HOVER"
                    )
                    self.nav.settled = 0.0
                    self.segment = None
                    self.cruising = True
                    self.transition("HOVER", step.time_s, "TAKEOFF_REFERENCE_COMPLETE")
                return
            if self.state == "LAND":
                if step.time_s > self.segment.end_s + self.settings["landing_guard_s"]:
                    self.terminate(step, "LANDING_GUARD_TIMEOUT")
                return
            before = self.nav.plans
            segment, _ = self.nav.plan.at(step.time_s)
            if (
                self.state == "HOVER"
                and step.time_s - segment.start_s >= self.settings["cruise_hold_s"] - 1e-10
                and not np.allclose(segment.end_m, self.nav.plan.goal, atol=1e-10, rtol=0)
            ):
                # The goal dwell is validated by the navigator before entering LAND.
                self.transition("REPLAN", step.time_s, "HOVER_DWELL_COMPLETE")
            self.nav.control(step, state, source)
            if self.nav.status == "COMPLETED":
                self.goal_reached(step, state)
            elif self.nav.plans > before:
                self.last_certificate = (
                    self.nav.plan.current.start_m.copy(),
                    self.nav.plan.current.end_m.copy(),
                )
                self.transition("NAVIGATE", step.time_s, "OBSERVED_SEGMENT_CERTIFIED")
                if self.first_navigation_at is None:
                    self.first_navigation_at = step.time_s
            elif self.state == "NAVIGATE" and segment.phase == "HOVER":
                self.transition("HOVER", step.time_s, "NAVIGATION_SEGMENT_COMPLETE")
        except NavigationRejected as error:
            self.begin_stop(step, state, str(error))

    def goal_reached(self, step, state):
        start = self.nav.plan.goal.copy()
        target = start.copy()
        target[2] = self.ground_target
        self._certify(step, start, target, "LAND")
        self._move(step, target, "LAND")

    def landed(self, step):
        if self.state == "LAND":
            self.transition("COMPLETED", step.time_s, "CONTACT_DWELL_AND_MOTOR_DECAY_COMPLETE")

    def report(self):
        return {
            "state": self.state,
            "transitions": self.transitions,
            "fault": self.failure,
            "vertical_corridors": self.corridors,
            "feedback_source": self.source,
            "first_navigation_at_s": self.first_navigation_at,
        }
