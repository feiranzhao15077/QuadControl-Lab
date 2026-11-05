"""Open speed-envelope fixture with a sensor-certified long straight curve."""

import math
import time

import numpy as np

from navigation.continuous_curve import polygon_length
from navigation.curve_certificate import CurveSegment, brake_family, certify_family, make_curve, norm_bound
from navigation.online import NavigationRejected
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.runtime_curve import PreparedCurve, PreparedCurveNavigator


class RunwayCurveNavigator(PreparedCurveNavigator):
    def __init__(self, *args, runway, **kwargs):
        super().__init__(*args, **kwargs)
        self.runway = runway
        self.last_runway_front = None

    def _try_roll(self, step, state, previous, reference, started):
        # The short entry leg ends at rest. The long leg is separately
        # admitted with its complete stop family before any acceleration.
        return "RUNWAY_ENTRY_KEEP_CERTIFIED_STOP"

    def control(self, step, state, source):
        super().control(step, state, source)
        current, reference = self.plan.at(step.time_s)
        if (not isinstance(current, CurveSegment)
                or np.linalg.norm(reference.velocity_ref_world_mps)
                < self.runway["forward_monitor_minimum_reference_speed_mps"]):
            return
        frame = self.latest_front[0] if self.latest_front else None
        key = frame.sequence if frame else None
        if (key == self.last_runway_front and frame is not None
                and step.time_s - frame.timestamp_s <= self.front["maximum_age_s"] + 1e-10):
            return
        if not self._front_allows(step, reference, self.active_curve_proof):
            raise NavigationRejected("RUNWAY_FORWARD_SIGHT_REJECTED")
        self.last_runway_front = key

    def _replan(self, step, start, state):
        if self.plans == 0:
            cruise_limits = self.plan.limits
            self.plan.limits = self.runway["entry_reference_limits"]
            try:
                return super()._replan(step, start, state)
            finally:
                self.plan.limits = cruise_limits

        started = time.perf_counter()
        deadline = started + self.protocol["planner"]["timeout_s"]
        try:
            route = plan_path(self.map, start, self.plan.goal, self.protocol["planner"])
        except PlanningRejected as error:
            raise NavigationRejected("RUNWAY_ROUTE_" + error.reason) from error
        path = route["lattice_path_enu_m"]
        target = self.plan.goal
        distance = float(np.linalg.norm(target - start))
        if (len(route["points_enu_m"]) != 2 or distance < self.runway["minimum_certified_leg_m"]
                or not self.map.line_free(start, target)):
            raise NavigationRejected("RUNWAY_STRAIGHT_ROUTE_REQUIRED")
        limits = self.plan.limits
        _, reference = self.plan.at(step.time_s)
        first = math.ceil(max(1.875 * distance / limits["speed_mps"],
                              math.sqrt((10 / math.sqrt(3)) * distance / limits["acceleration_mps2"]),
                              (60 * distance / limits["jerk_mps3"]) ** (1 / 3)) / .25)
        for tick in range(first, first + self.runway["duration_trials"]):
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                raise NavigationRejected("RUNWAY_PROOF_TIMEOUT")
            curve = make_curve(reference, step.time_s, target, tick * .25)
            proof = certify_family(self.map, curve, stop_s=self.stop_s, limits=limits,
                                   depth=self.settings["certificate_subdivision_depth"],
                                   timeout_s=remaining)
            if proof["accepted"] and time.perf_counter() < deadline:
                break
            self.event({"kind": "runway_candidate_rejected", "time_s": step.time_s,
                        "source": self.source, "proof": proof})
            if proof["reason"] == "DYNAMIC_BOUND":
                continue
            raise NavigationRejected("RUNWAY_PROOF_" + proof["reason"])
        else:
            raise NavigationRejected("RUNWAY_DYNAMICS")
        relative_stops = brake_family(curve, self.stop_s) - curve.controls[:, None, :]
        stop_bound = norm_bound(relative_stops, (3, 3))
        if stop_bound + 2 * self.protocol["tracking_budget_m"] > self.runway["stop_distance_m"]:
            self.event({"kind": "runway_stop_budget_rejected", "time_s": step.time_s,
                        "source": self.source, "reference_stop_displacement_bound_m": stop_bound,
                        "proof": proof})
            raise NavigationRejected("RUNWAY_STOP_DISTANCE_BUDGET")
        if time.perf_counter() >= deadline:
            raise NavigationRejected("RUNWAY_PROOF_TIMEOUT")
        charge = polygon_length(curve.controls)
        budget = self.executed_reference_length + charge
        if budget > self.settings["maximum_executed_path_m"]:
            raise NavigationRejected("RUNWAY_PATH_BUDGET")

        curve = PreparedCurve(curve.start_s, curve.duration_s, curve.controls)
        hold = Segment(curve.end_s, self.plan.time, target.copy(), target.copy(), "HOVER")
        self.plan.current, self.plan.hold = curve, hold
        self.plan.segments.extend((curve, hold))
        self.plan.arrivals[0] = (curve.end_s + self.settings["minimum_hold_s"], target.copy())
        self.active_curve_proof = proof
        self.map.certified_capsules.append((curve.start_m.copy(), target.copy()))
        self.map.spheres.append((target.copy(), self.map.radius))
        self.committed_points.append(target.tolist())
        self.visits[tuple(target)] = self.visits.get(tuple(target), 0) + 1
        self.remaining_route = path[-1:]
        self.map_revision_at_plan = self.map.revision
        self.executed_reference_length = budget
        self.plans += 1
        self.replans += 1
        self.rolling_commits += 1
        self.curve_commits += 1
        self.scene_revision += 1
        self.settled, self.status = 0., "NAVIGATE"
        wall = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
        self.event({"kind": "curve_plan_committed", "time_s": step.time_s,
                    "source": self.source, "proof": proof, "runway": True,
                    "reference_stop_displacement_bound_m": stop_bound,
                    "charged_control_polygon_m": charge, "cumulative_reference_budget_m": budget,
                    "accepted_position_enu_m": state.position_world_m.tolist(),
                    "planning_wall_s": wall, "derived_chord_certificate": True})
