"""A single certified sparse-forest turn followed by observed low-speed recovery."""

from copy import copy
import math
import time

import numpy as np

from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.curve_certificate import CurveSegment, brake_family, family_bounds, make_curve, norm_bound
from navigation.curve_runway_limited import LimitedRunwayTurnNavigator, split_runway_proof
from navigation.online import NavigationRejected, ObservedNavigator
from navigation.planner import PlanningRejected, plan_path
from navigation.runtime_curve import PreparedCurve


class SparseRunwayTurnNavigator(LimitedRunwayTurnNavigator):
    def _replan(self, step, start, state):
        if not self.active_splices:
            if self.plans == 1 and not np.array_equal(start, self.turn["launch_enu_m"]):
                raise NavigationRejected("RUNWAY_LAUNCH_NOT_REACHED")
            return super()._replan(step, start, state)
        limits = self.plan.limits
        self.plan.limits = self.runway["entry_reference_limits"]
        try:
            return ObservedNavigator._replan(self, step, start, state)
        finally:
            self.plan.limits = limits

    def ingest(self, step, state, source):
        proof = self.active_curve_proof
        if not proof or "span_certificates" not in proof:
            return super().ingest(step, state, source)
        packet = self.pending
        ObservedNavigator.ingest(self, step, state, source)
        segment = self.plan.current
        if packet is None or not isinstance(segment, CurveSegment) or step.time_s >= segment.end_s - 1e-10:
            return
        view = self.map.views[packet.view_index]
        hits = view.origin + (self.map.rays[packet.hit_mask] * packet.ranges_m[packet.hit_mask, None]) @ view.rotation.T
        for piece in proof["span_certificates"]:
            gap = np.maximum(np.maximum(piece["center_low_enu_m"] - hits,
                                        hits - piece["center_high_enu_m"]), 0.)
            if np.any(np.linalg.norm(gap, axis=1) < self.map.radius - self.map.margin - 1e-6):
                self.active_curve_proof = None
                raise NavigationRejected("ACTIVE_CURVE_OBSERVATION_CONTRADICTION")

    def _try_roll(self, step, state, previous, reference, started):
        if not isinstance(previous, CurveSegment):
            return "RUNWAY_ENTRY_KEEP_CERTIFIED_STOP"
        if self.active_splices:
            return "SPARSE_TURN_KEEP_CERTIFIED_STOP"
        prior = self.active_curve_proof
        if (not prior or not prior["accepted"] or prior["start_s"] != previous.start_s
                or prior["duration_s"] != previous.duration_s or prior["stop_duration_s"] != self.stop_s
                or not np.array_equal(prior["controls_enu_m"], previous.controls)):
            raise NavigationRejected("ACTIVE_CURVE_CERTIFICATE_MISSING")
        if not self._front_allows(step, reference, prior):
            return "FRONT_DEPTH_KEEP_PRIOR_CERTIFIED_CURVE"
        options = self.continuous
        t = step.time_s
        position_error = float(np.linalg.norm(state.position_world_m - reference.position_ref_world_m))
        velocity_error = float(np.linalg.norm(state.velocity_world_mps - reference.velocity_ref_world_mps))
        speed = float(np.linalg.norm(reference.velocity_ref_world_mps))
        decision = {
            "time_s": t, "source": self.source, "prior_certificate_sha256": prior["certificate_sha256"],
            "prior_start_s": previous.start_s, "prior_end_s": previous.end_s,
            "prior_map_revision": prior["map_revision"], "map_revision": self.map.revision,
            "latest_depth_time_s": self.last_depth_time, "position_error_m": position_error,
            "velocity_error_mps": velocity_error, "reference_speed_mps": speed,
            "budget_before_m": self.executed_reference_length,
        }

        def reject(reason, **extra):
            self.event({**decision, **extra, "kind": "active_curve_decision", "outcome": reason,
                        "retained_certificate_sha256": prior["certificate_sha256"],
                        "budget_after_m": self.executed_reference_length})
            return reason

        if (position_error > self.settings["settled_error_m"]
                or velocity_error > options["maximum_velocity_error_mps"]
                or speed < options["minimum_reference_speed_mps"]
                or previous.end_s - t < options["minimum_remaining_s"]
                or not 0 <= t - self.last_depth_time <= self.protocol["sensor"]["maximum_age_s"] + 1e-10):
            return reject("ACTIVE_CURVE_STATE_OR_TIMING_KEEP_PRIOR")
        target = np.array(self.turn["turn_endpoint_enu_m"])
        delta = target - reference.position_ref_world_m
        distance = float(np.linalg.norm(delta))
        if distance > options["maximum_lookahead_m"] or delta @ reference.velocity_ref_world_mps <= 0:
            return reject("ACTIVE_CURVE_TARGET_KEEP_PRIOR")
        decision["target_enu_m"] = target.tolist()
        deadline = started + self.sight["active_planning_budget_s"]
        try:
            route = plan_path(self.map, previous.end_m, target,
                              {**self.protocol["planner"], "timeout_s": max(0., deadline - time.perf_counter())})
        except PlanningRejected as error:
            return reject("ACTIVE_CURVE_ROUTE_REJECTED_KEEP_PRIOR", route_reason=error.reason)
        if len(route["points_enu_m"]) != 2:
            return reject("ACTIVE_CURVE_TARGET_KEEP_PRIOR")

        limits = self.plan.limits
        first = math.ceil(max(1., distance / limits["speed_mps"]) / .25)
        for tick in range(first, first + options["maximum_duration_trials"]):
            if time.perf_counter() >= deadline:
                return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
            curve = make_curve(reference, t, target, tick * .25)
            net = brake_family(curve, self.stop_s)
            motion, braking = curve.motion_bounds(), family_bounds(net, self.stop_s)
            if all(max(motion[key], braking[key]) <= limits[key] for key in limits):
                break
        else:
            return reject("ACTIVE_CURVE_DYNAMICS_KEEP_PRIOR")
        stop_bound = norm_bound(net - curve.controls[:, None, :], (3, 3))
        if stop_bound + 2 * self.protocol["tracking_budget_m"] > self.runway["stop_distance_m"]:
            return reject("ACTIVE_CURVE_STOP_DISTANCE_KEEP_PRIOR")
        depth = self.settings["certificate_subdivision_depth"]
        proof = split_runway_proof(self.map, curve, self.stop_s, limits, depth,
                                   self.turn["turn_split_depth"], deadline)
        if not proof["accepted"] or time.perf_counter() >= deadline:
            return reject("ACTIVE_CURVE_PROOF_REJECTED_KEEP_PRIOR", proof=proof)
        # A union of curved spans does not certify the direct chord used by the
        # inherited commit. Test it separately without mutating retained evidence.
        scratch = copy(self.map)
        scratch.certified_capsules = self.map.certified_capsules.copy()
        if not scratch.certify(curve.start_m, target, depth)[0]:
            return reject("ACTIVE_CURVE_CHORD_KEEP_PRIOR", proof=proof)
        old_charge = polygon_length(previous.controls)
        prefix = executed_prefix_length(previous, t)
        charge = polygon_length(curve.controls)
        budget = self.executed_reference_length - old_charge + prefix + charge
        if budget > self.settings["maximum_executed_path_m"]:
            return reject("ACTIVE_CURVE_PATH_BUDGET_KEEP_PRIOR")
        prepared = PreparedCurve(t, curve.duration_s, curve.controls)
        if time.perf_counter() >= deadline:
            return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR", proof=proof)
        decision.update(runway=True, reference_stop_displacement_bound_m=stop_bound,
                        independently_certified_chord=True)
        self._commit_active_curve(step, state, previous, route["lattice_path_enu_m"],
                                  prepared, proof, charge, budget, prefix, old_charge, decision, started)
        self.last_runway_front = self.latest_front[0].sequence
        return "ACCEPTED"
