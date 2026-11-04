"""Experimental curved splice admission with a complete standard-stop-family certificate."""

import math
import time

import numpy as np

from navigation.curve_certificate import (
    CurveSegment,
    brake_family,
    certify_family,
    family_bounds,
    make_curve,
)
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.rolling import RollingNavigator

MODEL = "OBSERVED_CURVED_ROLLING_EXPERIMENT_V1"


class CurveNavigator(RollingNavigator):
    def __init__(self, *args, curve_settings, **kwargs):
        super().__init__(*args, **kwargs)
        self.curve_settings = curve_settings
        self.curve_commits = 0
        self.active_curve_proof = None

    def _admit_certified_curve(self, step, proof):
        """Allow an experiment to deny a proved curve before any commit side effects."""
        return True

    def _try_roll(self, step, state, previous, reference, started):
        if isinstance(previous, CurveSegment):
            return "CURVE_IN_PROGRESS_KEEP_CERTIFIED_STOP"
        reason = super()._try_roll(step, state, previous, reference, started)
        if reason != "NO_CERTIFIED_COLLINEAR_EXTENSION_KEEP_PRIOR_STOP":
            return reason
        timeout = self.protocol["planner"]["timeout_s"]
        remaining = timeout - (time.perf_counter() - started)
        if remaining <= 0:
            return "CURVE_TIME_BUDGET_KEEP_PRIOR_STOP"
        try:
            path = plan_path(self.map, previous.end_m, self.plan.goal,
                             {**self.protocol["planner"], "timeout_s": remaining})[
                                 "lattice_path_enu_m"]
        except PlanningRejected:
            return "CURVE_NO_OBSERVED_PATH_KEEP_PRIOR_STOP"
        if len(path) < 2:
            return "CURVE_NO_NEXT_LEG_KEEP_PRIOR_STOP"
        target = np.array(path[1], float)
        incoming, outgoing = previous.end_m - previous.start_m, target - previous.end_m
        distance = float(np.linalg.norm(outgoing))
        cosine = float(incoming @ outgoing / (np.linalg.norm(incoming) * distance))
        if abs(distance - .5) > 1e-10 or not -1e-10 <= cosine < 1 - 1e-9:
            return "CURVE_NO_IMMEDIATE_CORNER_KEEP_PRIOR_STOP"
        if self.visits.get(tuple(target), 0) and not np.allclose(target, self.plan.goal):
            return "CURVE_VISITED_KEEP_PRIOR_STOP"
        limits = {k: self.plan.limits[k] for k in ("speed_mps", "acceleration_mps2", "jerk_mps3")}
        first = math.ceil(max(1., float(np.linalg.norm(target - reference.position_ref_world_m))
                              / limits["speed_mps"]) / .25)
        curve = None
        for tick in range(first, first + 160):
            if time.perf_counter() - started >= timeout:
                return "CURVE_TIME_BUDGET_KEEP_PRIOR_STOP"
            candidate = make_curve(reference, step.time_s, target, tick * .25)
            if any(v > limits[k] for k, v in candidate.motion_bounds().items()):
                continue
            bounds = family_bounds(brake_family(candidate, 2.), 2.)
            if all(v <= limits[k] for k, v in bounds.items()):
                curve = candidate
                break
        if curve is None:
            return "CURVE_DYNAMICS_KEEP_PRIOR_STOP"
        # Charge the FULL replacement control-polygon length, without refunding old remainder.
        # This remains a conservative upper budget, including every already charged segment.
        charge = float(np.linalg.norm(np.diff(curve.controls, axis=0), axis=1).sum())
        if self.executed_reference_length + charge > self.settings["maximum_executed_path_m"]:
            return "CURVE_PATH_BUDGET_KEEP_PRIOR_STOP"
        proof = certify_family(
            self.map, curve, stop_s=2., limits=limits,
            depth=self.settings["certificate_subdivision_depth"], max_cells=65536,
            timeout_s=max(0., timeout - (time.perf_counter() - started)),
        )
        if not proof["accepted"] or time.perf_counter() - started >= timeout:
            self.event({"kind": "curve_proof_rejected", "time_s": step.time_s,
                        "source": self.source, "proof": proof, "admitted": False})
            return "CURVE_UNCERTIFIED_KEEP_PRIOR_STOP"
        if not self._admit_certified_curve(step, proof):
            return "CURVE_ADMISSION_DENIED_KEEP_PRIOR_STOP"
        self.plan.current = curve
        self.plan.hold = Segment(curve.end_s, self.plan.time, target.copy(), target.copy(), "HOVER")
        self.plan.segments.extend([curve, self.plan.hold])
        if np.linalg.norm(target - self.plan.goal) < 1e-10:
            self.plan.arrivals[0] = (curve.end_s + self.settings["minimum_hold_s"], target.copy())
        # H is convex and contains both endpoints, so its proved H+ball(R) also proves this chord.
        self.map.certified_capsules.append((curve.start_m.copy(), target.copy()))
        self.map.spheres.append((target.copy(), self.map.radius))
        self.committed_points.append(target.tolist())
        self.visits[tuple(target)] = self.visits.get(tuple(target), 0) + 1
        self.executed_reference_length += charge
        self.plans += 1
        self.replans += 1
        self.rolling_commits += 1
        self.curve_commits += 1
        self.active_curve_proof = proof
        if self.map.revision > self.map_revision_at_plan and path != self.remaining_route:
            self.observation_path_changes += 1
        self.map_revision_at_plan = self.map.revision
        self.remaining_route = path[1:]
        self.scene_revision += 1
        self.settled, self.status = 0., "NAVIGATE"
        wall = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
        self.event({"kind": "curve_plan_committed", "time_s": step.time_s,
                    "source": self.source, "proof": proof,
                    "bypassed_stop_enu_m": previous.end_m.tolist(),
                    "charged_control_polygon_m": charge,
                    "cumulative_reference_budget_m": self.executed_reference_length,
                    "accepted_position_enu_m": state.position_world_m.tolist(),
                    "planning_wall_s": wall, "derived_chord_certificate": True})
        return "ACCEPTED"

    def report(self):
        report = super().report()
        report["rolling"].update(model=MODEL, curve_commits=self.curve_commits,
                                  straight_commits=self.rolling_commits - self.curve_commits,
                                  scope="EXPERIMENTAL_CURVE_AND_STRAIGHT_SPLICES",
                                  budget_policy="FULL_CURVE_POLYGON_NO_REMAINDER_REFUND")
        return report
