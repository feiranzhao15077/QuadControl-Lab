"""Reach the certified acceleration corridor from the original forest start."""

import math
import time

import numpy as np

from navigation.continuous_curve import polygon_length
from navigation.curve_certificate import brake_family, family_bounds, make_curve, norm_bound
from navigation.curve_runway_limited import split_runway_proof
from navigation.curve_runway_sparse import SparseRunwayTurnNavigator
from navigation.curve_speed import SpeedCurveMission
from navigation.online import NavigationRejected, ObservedNavigator
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.runtime_curve import PreparedCurve


class ApproachRunwayNavigator(SparseRunwayTurnNavigator):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.runway_started = False

    def _replan(self, step, start, state):
        if self.active_splices:
            return super()._replan(step, start, state)
        if self.runway_started:
            raise NavigationRejected("RUNWAY_TURN_NOT_ADMITTED")
        launch = np.array(self.turn["launch_enu_m"])
        if not np.array_equal(start, launch):
            goal, limits = self.plan.goal, self.plan.limits
            arrivals = self.plan.arrivals[:]
            self.plan.goal = launch
            self.plan.limits = self.runway["entry_reference_limits"]
            try:
                return ObservedNavigator._replan(self, step, start, state)
            finally:
                self.plan.goal, self.plan.limits = goal, limits
                self.plan.arrivals[:] = arrivals
        return self._launch(step, start, state)

    def _launch(self, step, start, state):
        # The older runway class binds launch to the second plan. This stage
        # admits the same curve after any number of independently certified
        # approach segments, preserving their counters and cumulative budget.
        started = time.perf_counter()
        deadline = started + self.protocol["planner"]["timeout_s"]
        target = np.array(self.turn["straight_endpoint_enu_m"])
        distance = float(np.linalg.norm(target - start))
        try:
            route = plan_path(self.map, start, target, self.protocol["planner"])
        except PlanningRejected as error:
            raise NavigationRejected("RUNWAY_ROUTE_" + error.reason) from error
        if (len(route["points_enu_m"]) != 2 or distance < self.runway["minimum_certified_leg_m"]
                or np.count_nonzero(target - start) != 1):
            raise NavigationRejected("RUNWAY_STRAIGHT_ROUTE_REQUIRED")
        _, reference = self.plan.at(step.time_s)
        limits = self.plan.limits
        first = math.ceil(max(1.875 * distance / limits["speed_mps"],
                              math.sqrt((10 / math.sqrt(3)) * distance / limits["acceleration_mps2"]),
                              (60 * distance / limits["jerk_mps3"]) ** (1 / 3)) / .25)
        for tick in range(first, first + self.runway["duration_trials"]):
            if time.perf_counter() >= deadline:
                raise NavigationRejected("RUNWAY_PROOF_TIMEOUT")
            curve = make_curve(reference, step.time_s, target, tick * .25)
            net = brake_family(curve, self.stop_s)
            motion, braking = curve.motion_bounds(), family_bounds(net, self.stop_s)
            if all(max(motion[key], braking[key]) <= limits[key] for key in limits):
                break
        else:
            raise NavigationRejected("RUNWAY_DYNAMICS")
        stop_bound = norm_bound(net - curve.controls[:, None, :], (3, 3))
        if stop_bound + 2 * self.protocol["tracking_budget_m"] > self.runway["stop_distance_m"]:
            raise NavigationRejected("RUNWAY_STOP_DISTANCE_BUDGET")
        proof = split_runway_proof(self.map, curve, self.stop_s, limits,
                                   self.settings["certificate_subdivision_depth"],
                                   self.turn["split_depth"], deadline)
        if not proof["accepted"] or time.perf_counter() >= deadline:
            self.event({"kind": "runway_candidate_rejected", "time_s": step.time_s,
                        "source": self.source, "proof": proof})
            raise NavigationRejected("RUNWAY_PROOF_" + (proof["reason"] if not proof["accepted"] else "TIMEOUT"))
        charge = polygon_length(curve.controls)
        budget = self.executed_reference_length + charge
        if budget > self.settings["maximum_executed_path_m"]:
            raise NavigationRejected("RUNWAY_PATH_BUDGET")
        curve = PreparedCurve(curve.start_s, curve.duration_s, curve.controls)
        hold = Segment(curve.end_s, self.plan.time, target.copy(), target.copy(), "HOVER")
        if time.perf_counter() >= deadline:
            raise NavigationRejected("RUNWAY_PROOF_TIMEOUT")
        self.event({"kind": "approach_complete", "time_s": step.time_s, "source": self.source,
                    "launch_enu_m": start.tolist(), "prior_plans": self.plans,
                    "retained_map_revision": self.map.revision,
                    "reference_budget_before_m": self.executed_reference_length,
                    "position_used_enu_m": state.position_world_m.tolist(),
                    "velocity_used_enu_mps": state.velocity_world_mps.tolist()})
        self.plan.current, self.plan.hold, self.active_curve_proof = curve, hold, proof
        self.plan.segments.extend((curve, hold))
        self.map.certified_capsules.append((start.copy(), target.copy()))
        self.map.spheres.append((target.copy(), self.map.radius))
        self.committed_points.append(target.tolist())
        self.visits[tuple(target)] = self.visits.get(tuple(target), 0) + 1
        self.remaining_route = route["lattice_path_enu_m"][-1:]
        self.map_revision_at_plan = self.map.revision
        self.executed_reference_length = budget
        self.plans += 1
        self.replans += 1
        self.rolling_commits += 1
        self.curve_commits += 1
        self.scene_revision += 1
        self.settled, self.status, self.runway_started = 0., "NAVIGATE", True
        wall = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
        self.event({"kind": "curve_plan_committed", "time_s": step.time_s,
                    "source": self.source, "proof": proof, "runway": True,
                    "reference_stop_displacement_bound_m": stop_bound,
                    "charged_control_polygon_m": charge, "cumulative_reference_budget_m": budget,
                    "accepted_position_enu_m": state.position_world_m.tolist(),
                    "planning_wall_s": wall, "derived_chord_certificate": True})


class ApproachRunwayMission(SpeedCurveMission):
    def __init__(self, tier, task, base, continuous, sight):
        super().__init__(tier, task, base, continuous, sight)
        old = self.navigator
        self.navigator = ApproachRunwayNavigator(
            old.protocol, self.case["start_m"], self.case["goal_m"], old.source, old.plan.limits,
            rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
            stop_s=old.stop_s, role="nominal", front=old.front, sight=old.sight,
            calibration_settings=self.front_camera.config, runway=old.runway, turn=old.turn,
        )
        self.navigator.map = old.map
        self._scene(force=True)
