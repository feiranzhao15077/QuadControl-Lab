"""Separate closed-loop experiment; original straight-certificate missions stay frozen."""

import copy
import hashlib
import json
from dataclasses import replace

import numpy as np

from navigation.curve_certificate import MODEL, CurveSegment
from navigation.curve_navigation import CurveNavigator
from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_forest_development import configuration
from navigation.mission import MissionCoordinator, StopSegment
from navigation.reference import Segment
from navigation.rolling_forest import ROOT
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL
from navigation.screened_clearance import ScreenedContinuousAudit

SPEC = ROOT / "configs/autonomy/curve_flight_v1.json"


class CurveCoordinator(MissionCoordinator):
    def begin_stop(self, step, state, reason):
        current, reference = self.reference.at(step.time_s)
        if not isinstance(current, CurveSegment):
            return super().begin_stop(step, state, reason)
        proof = self.nav.active_curve_proof
        stop = StopSegment.from_reference(step.time_s, self.settings["stop_duration_s"], reference)
        valid = (proof is not None and proof["accepted"] and proof["model"] == MODEL
                 and self.state in {"NAVIGATE", "REPLAN", "HOVER"}
                 and proof["start_s"] == current.start_s
                 and proof["duration_s"] == current.duration_s
                 and np.array_equal(proof["controls_enu_m"], current.controls)
                 and proof["stop_duration_s"] == self.settings["stop_duration_s"])
        if valid:
            identity = {k: v for k, v in proof.items() if k not in {"wall_s", "certificate_sha256"}}
            valid = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":"),
                                              allow_nan=False).encode()).hexdigest() \
                == proof["certificate_sha256"]
        if not valid or not (np.all(stop.points >= proof["center_low_enu_m"])
                             and np.all(stop.points <= proof["center_high_enu_m"])):
            self.terminate(step, reason + ": STOP_OUTSIDE_CURVE_FAMILY_CERTIFICATE")
        self.failure = {
            "reason": reason, "time_s": step.time_s, "step_index": step.step_index,
            "policy": "CERTIFIED_STOP_HOVER_THEN_TERMINATE", "certificate_model": MODEL,
            "curve_certificate_sha256": proof["certificate_sha256"],
            "certificate_center_low_enu_m": proof["center_low_enu_m"],
            "certificate_center_high_enu_m": proof["center_high_enu_m"],
            "stop_control_points_enu_m": stop.points.tolist(), "source": self.source,
            "position_used_enu_m": state.position_world_m.tolist(),
            "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
        }
        self.event({"kind": "mission_fault", **self.failure})
        self.nav.pending = None
        self.segment = stop
        self.hold = Segment(stop.end_s, self.reference.time, stop.end_m.copy(), stop.end_m.copy(),
                            "HOVER")
        self.settled = 0.
        self.transition("HOVER", step.time_s, "BRAKING_INSIDE_CURVE_FAMILY_CERTIFICATE")


class CurveMission(ForestMission):
    def __init__(self, role):
        spec = json.loads(SPEC.read_text())
        if role not in {"nominal", "stale_depth"}:
            raise ValueError("Unknown curve flight role")
        _, _, protocol, case = configuration("forest_l2_medium")
        protocol, case = copy.deepcopy((protocol, case))
        protocol["protocol_id"] = spec["protocol_id"]
        protocol["curve_experiment"] = {"role": role, "settings": spec["settings"]}
        case["id"] = "curve-l2-" + role
        protocol["reachable"] = [case]
        forest, _, _ = forest_configuration(2)
        base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
        super().__init__(forest, protocol, case, True, base)
        old = self.navigator
        self.navigator = CurveNavigator(old.protocol, case["start_m"], case["goal_m"], old.source,
                                         old.plan.limits, rolling=spec["settings"],
                                         curve_settings=spec["settings"])
        self.role, self.fault_at = role, None
        self.audit = ScreenedContinuousAudit(self.world)
        self.protocol["clearance_audit_execution"] = CLEARANCE_MODEL
        self._scene(force=True)

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - .02
        self.coordinator = CurveCoordinator(self.navigator, self.protocol["mission"],
                                             initial_position, ground_target)
        return self.coordinator.reference

    def transform_depth(self, step, packet):
        if self.role == "stale_depth" and self.navigator.curve_commits:
            if self.fault_at is None:
                self.fault_at = step.time_s + 1.
            if step.time_s >= self.fault_at - 1e-10:
                self._injected(step, "STALE_DEPTH_DURING_CURVE")
                return replace(packet, timestamp_s=packet.timestamp_s - .15)
        return packet
