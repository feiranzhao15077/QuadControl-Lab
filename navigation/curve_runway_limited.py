"""Certify a straight runway in consecutive parameter intervals."""

import hashlib
import json
import math
import time

import numpy as np

from navigation.continuous_curve import polygon_length
from navigation.curve_certificate import (
    brake_family, certify_family, family_bounds, make_curve, norm_bound, split_axis,
)
from navigation.curve_runway_turn import RunwayTurnNavigator
from navigation.online import NavigationRejected
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.runtime_curve import PreparedCurve


def split_runway_proof(space, curve, stop_s, limits, depth, split_depth, deadline):
    pieces = [curve.controls]
    for _ in range(split_depth):
        pieces = [half for points in pieces for half in split_axis(points, 0)]
    started = time.perf_counter()
    dt = curve.duration_s / len(pieces)
    proofs = []
    for index, points in enumerate(pieces):
        part = PreparedCurve(curve.start_s + index * dt, dt, points)
        proof = certify_family(space, part, stop_s=stop_s, limits=limits, depth=depth,
                               timeout_s=max(0., deadline - time.perf_counter()))
        if not proof["accepted"]:
            return proof
        proofs.append({key: value for key, value in proof.items() if key != "wall_s"})
    composite = {
        **proofs[0], "start_s": curve.start_s, "duration_s": curve.duration_s,
        "controls_enu_m": curve.controls.tolist(), "span_certificates": proofs,
        "motion_bounds": curve.motion_bounds(),
        "brake_family_bounds": family_bounds(brake_family(curve, stop_s), stop_s),
        "center_low_enu_m": np.min([p["center_low_enu_m"] for p in proofs], axis=0).tolist(),
        "center_high_enu_m": np.max([p["center_high_enu_m"] for p in proofs], axis=0).tolist(),
        "checked_cells": sum(p["checked_cells"] for p in proofs),
        "covered_cells": sum(p["covered_cells"] for p in proofs),
    }
    for key in ("witness", "leaf_bounds_sha256", "certificate_sha256"):
        del composite[key]
    composite["certificate_sha256"] = hashlib.sha256(json.dumps(
        composite, sort_keys=True, separators=(",", ":"), allow_nan=False,
    ).encode()).hexdigest()
    composite["wall_s"] = time.perf_counter() - started
    return composite


class LimitedRunwayTurnNavigator(RunwayTurnNavigator):
    def _replan(self, step, start, state):
        if self.plans != 1:
            return super()._replan(step, start, state)
        started = time.perf_counter()
        deadline = started + self.protocol["planner"]["timeout_s"]
        target = np.asarray(self.turn["straight_endpoint_enu_m"], dtype=float)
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
        self.plan.current, self.plan.hold, self.active_curve_proof = curve, hold, proof
        self.plan.segments.extend((curve, hold))
        self.map.certified_capsules.append((curve.start_m.copy(), target.copy()))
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
        self.settled, self.status = 0., "NAVIGATE"
        wall = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
        self.event({"kind": "curve_plan_committed", "time_s": step.time_s,
                    "source": self.source, "proof": proof, "runway": True,
                    "reference_stop_displacement_bound_m": stop_bound,
                    "charged_control_polygon_m": charge, "cumulative_reference_budget_m": budget,
                    "accepted_position_enu_m": state.position_world_m.tolist(),
                    "planning_wall_s": wall, "derived_chord_certificate": True})
