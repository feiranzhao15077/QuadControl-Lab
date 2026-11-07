"""Isolated owner-side dispatch for independently verified moving-main/stop-tail pairs.

No planner, sensor or plant. A future mission integration must retain the real
tracking, current/activation forward-depth and new-observation gates. This module
does not qualify those gates or the full 100ms planning service.
"""

import copy
import time
from dataclasses import dataclass

import numpy as np

from navigation.async_curve import proof_identity
from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.curve_mission import CurveCoordinator
from navigation.mission import MissionCoordinator
from navigation.online import NavigationRejected
from navigation.reference import Segment
from navigation.runtime_curve import PreparedCurve
from navigation.through_curve import certificate_digest

MODEL = "VERIFIED_MAIN_TAIL_OWNER_DISPATCH_V1"


@dataclass(frozen=True, init=False)
class VerifiedThroughLeg:
    main: PreparedCurve
    tail: PreparedCurve
    certificate: dict
    _verified_digest: str

    def __init__(self):
        raise TypeError("Use independent from_certificate admission")

    @classmethod
    def from_certificate(cls, space, certificate, settings):
        # Deliberately separate expensive independent admission from dispatch.
        # This is diagnostic admission, not a measured realtime service.
        from tools.audit_through_curve import verify

        certificate = copy.deepcopy(certificate)
        verify(space, certificate, settings)
        segments = [PreparedCurve(certificate[key + "_start_s"],
                                  certificate[key + "_duration_s"],
                                  certificate[key + "_controls_enu_m"])
                    for key in ("main", "tail")]
        leg = object.__new__(cls)
        for name, value in zip(("main", "tail", "certificate", "_verified_digest"),
                               (*segments, certificate, certificate["certificate_sha256"]),
                               strict=True):
            object.__setattr__(leg, name, value)
        return leg

    @property
    def charge(self):
        return polygon_length(self.main.controls) + polygon_length(self.tail.controls)

    def valid(self):
        c = self.certificate
        return (c["accepted"] and certificate_digest(c) == c["certificate_sha256"]
                == self._verified_digest
                and all(proof_identity(p) == p["certificate_sha256"]
                        for p in c["proofs"].values())
                and all(np.array_equal(segment.controls, c[key + "_controls_enu_m"])
                        and segment.start_s == c[key + "_start_s"]
                        and segment.duration_s == c[key + "_duration_s"]
                        for key, segment in (("main", self.main), ("tail", self.tail))))

    def prefix_charge(self, t):
        if not self.main.start_s <= t <= self.tail.end_s:
            raise ValueError("Executed prefix time outside main/tail")
        if t <= self.main.end_s:
            return executed_prefix_length(self.main, t)
        return polygon_length(self.main.controls) + executed_prefix_length(self.tail, t)


class ThroughRuntimePlan:
    """Reference-time dispatch and atomic replacement; time comes from the owner.

    The attached navigator is a binding target, not a newly enabled planner.
    Callers may read sample(t) without advancing owner time. at(t) advances the
    owner monotonically and publishes the matching proof before fault dispatch.
    """

    def __init__(self, nav, leg, *, maximum_path_m, historical_charge_m=0.,
                 maximum_time_s=450., clock=time.perf_counter):
        if (not leg.valid() or not np.isfinite(maximum_path_m) or maximum_path_m <= 0
                or not np.isfinite(historical_charge_m) or historical_charge_m < 0
                or not np.isfinite(maximum_time_s) or maximum_time_s <= leg.tail.end_s):
            raise ValueError("Invalid verified main/tail runtime")
        if historical_charge_m + leg.charge > maximum_path_m:
            raise NavigationRejected("THROUGH_PATH_BUDGET")
        self.nav, self.leg, self.clock = nav, leg, clock
        self.maximum_path_m, self.historical_charge = maximum_path_m, historical_charge_m
        self.time = maximum_time_s
        self.segments = [leg.main, leg.tail]
        self.arrivals = []
        self.goal = leg.tail.end_m.copy()
        self.last_time = leg.main.start_s
        self.pending = None
        self.phase = None
        self.current = leg.main
        self._publish(self.last_time)
        self._event("through_runtime_installed", self.last_time, charge_m=self.total_charge)

    @property
    def total_charge(self):
        return self.historical_charge + self.leg.charge

    def _event(self, kind, t, **extra):
        self.nav.event({"kind": kind, "time_s": t, "model": MODEL,
                        "bundle_sha256": self.leg.certificate["certificate_sha256"], **extra})

    def sample(self, t):
        if not np.isfinite(t) or t < self.leg.main.start_s:
            raise ValueError("Reference query before installed main")
        if t < self.leg.main.end_s:
            return "main", self.leg.main
        if t < self.leg.tail.end_s:
            return "tail", self.leg.tail
        point = self.leg.tail.end_m
        return "hold", Segment(self.leg.tail.end_s, self.time, point, point, "HOVER")

    def _publish(self, t):
        phase, current = self.sample(t)
        if phase != self.phase:
            if not self.leg.valid():
                raise NavigationRejected("THROUGH_CERTIFICATE_BINDING")
            self.phase, self.current = phase, current
            key = "main" if phase == "main" else "tail"
            self.nav.active_curve_proof = self.leg.certificate["proofs"][key]
            self.hold = self.sample(self.leg.tail.end_s)[1]
            self._event("through_reference_transition", t, phase=phase,
                        curve_certificate_sha256=self.nav.active_curve_proof["certificate_sha256"])

    def cancel(self, t, reason):
        if self.pending is not None:
            self._event("through_replacement_rejected", t, reason=reason,
                        proposal_sha256=self.pending["leg"].certificate["certificate_sha256"])
            self.pending = None

    def arm(self, t, leg, *, request_started_wall, service_budget_s):
        if (not np.isfinite(request_started_wall) or not np.isfinite(service_budget_s)
                or service_budget_s <= 0 or request_started_wall > self.clock() or not leg.valid()
                or not self.last_time <= t < leg.main.start_s < self.leg.tail.end_s):
            raise ValueError("Invalid future replacement or owner time")
        if self.pending is not None:
            raise NavigationRejected("THROUGH_TRANSACTION_ALREADY_PENDING")
        if self.clock() - request_started_wall >= service_budget_s:
            self._event("through_replacement_rejected", t, reason="SERVICE_DEADLINE")
            return False
        _, prior = self.sample(leg.main.start_s)
        old, new = prior.evaluate(leg.main.start_s), leg.main.evaluate(leg.main.start_s)
        if any(np.max(np.abs(getattr(old, field) - getattr(new, field))) > 1e-10
               for field in ("position_ref_world_m", "velocity_ref_world_mps",
                             "acceleration_ref_world_mps2")):
            self._event("through_replacement_rejected", t, reason="PVA_DISCONTINUITY")
            return False
        service = self.clock() - request_started_wall
        if service >= service_budget_s:
            self._event("through_replacement_rejected", t, reason="SERVICE_DEADLINE")
            return False
        self.pending = {"leg": leg, "service_s": service, "monitor_s": 0.,
                        "budget_s": service_budget_s,
                        "prior": self.leg.certificate["certificate_sha256"]}
        self._event("through_replacement_armed", t, future_start_s=leg.main.start_s)
        return True

    def at(self, t):
        if not np.isfinite(t) or t < self.last_time:
            raise NavigationRejected("THROUGH_OWNER_TIME_REVERSED")
        self.last_time = t
        if self.pending is not None:
            started = self.clock()
            pending = self.pending
            join = pending["leg"].main.start_s
            if pending["service_s"] + pending["monitor_s"] >= pending["budget_s"]:
                self.cancel(t, "SERVICE_DEADLINE")
            elif t > join:
                self.cancel(t, "MISSED_FUTURE_START")
            elif t == join:
                self._replace(t, started)
            pending["monitor_s"] += self.clock() - started
        self._publish(t)
        return self.current, self.current.evaluate(t)

    def _replace(self, t, started):
        pending = self.pending
        new = pending["leg"]
        if (not self.leg.valid() or not new.valid()
                or pending["prior"] != self.leg.certificate["certificate_sha256"]):
            self.cancel(t, "CERTIFICATE_BINDING_CHANGED")
            return
        prefix = self.leg.prefix_charge(new.main.start_s)
        historical = self.historical_charge + prefix
        if historical + new.charge > self.maximum_path_m:
            self.cancel(t, "PATH_BUDGET")
            return
        service = pending["service_s"] + pending["monitor_s"] + self.clock() - started
        if service >= pending["budget_s"]:
            self.cancel(t, "ACTIVATION_SERVICE_BUDGET")
            return
        self.leg, self.historical_charge, self.phase = new, historical, None
        self.pending = None
        self.segments.extend((new.main, new.tail))
        self.goal = new.tail.end_m.copy()
        self._event("through_replacement_committed", t, executed_prefix_charge_m=prefix,
                    cumulative_reference_budget_m=self.total_charge, service_wall_s=service)


class ThroughRuntimeCoordinator(CurveCoordinator):
    """Use the existing stop guard for main/tail, including a fault in the tail."""

    def begin_stop(self, step, state, reason):
        plan = self.nav.plan
        if not isinstance(plan, ThroughRuntimePlan):
            return super().begin_stop(step, state, reason)
        plan.cancel(step.time_s, "MISSION_FAULT")
        current, _ = self.reference.at(step.time_s)
        if not plan.leg.valid():
            self.terminate(step, reason + ": THROUGH_CERTIFICATE_BINDING")
        if current.phase == "HOVER":
            # The independently certified tail contains its terminal envelope.
            # At rest the unchanged stop is this point, never the moving endpoint.
            if (plan.phase != "hold" or self.nav.active_curve_proof is not
                    plan.leg.certificate["proofs"]["tail"]
                    or self.settings["stop_duration_s"] != plan.leg.certificate["stop_duration_s"]):
                self.terminate(step, reason + ": THROUGH_HOLD_BINDING")
            self.last_certificate = (current.end_m.copy(), current.end_m.copy())
            return MissionCoordinator.begin_stop(self, step, state, reason)
        return super().begin_stop(step, state, reason)
