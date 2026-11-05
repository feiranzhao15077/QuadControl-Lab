"""Observed-space continuation from the qualified straight runway."""

import math
import time

import numpy as np

from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.curve_certificate import CurveSegment, brake_family, certify_family, make_curve, norm_bound
from navigation.curve_runway import RunwayCurveNavigator
from navigation.online import NavigationRejected
from navigation.planner import PlanningRejected, plan_path
from navigation.runtime_curve import PreparedCurve


class RunwayTurnNavigator(RunwayCurveNavigator):
    def __init__(self, *args, turn, deny_turn=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.turn = turn
        self.deny_turn = deny_turn

    def _replan(self, step, start, state):
        if self.plans >= 2:
            raise NavigationRejected("RUNWAY_TURN_NOT_ADMITTED")
        goal = self.plan.goal
        arrivals = self.plan.arrivals[:]
        self.plan.goal = np.asarray(self.turn["straight_endpoint_enu_m"], dtype=float)
        try:
            super()._replan(step, start, state)
        finally:
            self.plan.goal = goal
            self.plan.arrivals[:] = arrivals

    def _try_roll(self, step, state, previous, reference, started):
        if not isinstance(previous, CurveSegment):
            return super()._try_roll(step, state, previous, reference, started)
        prior = self.active_curve_proof
        if (prior is None or not prior["accepted"] or prior["start_s"] != previous.start_s
                or prior["duration_s"] != previous.duration_s or prior["stop_duration_s"] != self.stop_s
                or not np.array_equal(prior["controls_enu_m"], previous.controls)):
            raise NavigationRejected("ACTIVE_CURVE_CERTIFICATE_MISSING")
        if not self._front_allows(step, reference, prior):
            return "FRONT_DEPTH_KEEP_PRIOR_CERTIFIED_CURVE"
        options = self.continuous
        position_error = float(np.linalg.norm(state.position_world_m - reference.position_ref_world_m))
        velocity_error = float(np.linalg.norm(state.velocity_world_mps - reference.velocity_ref_world_mps))
        speed = float(np.linalg.norm(reference.velocity_ref_world_mps))
        age = step.time_s - self.last_depth_time
        decision = {
            "kind": "active_curve_decision", "time_s": step.time_s, "source": self.source,
            "prior_certificate_sha256": prior["certificate_sha256"],
            "prior_start_s": previous.start_s, "prior_end_s": previous.end_s,
            "prior_map_revision": prior["map_revision"], "map_revision": self.map.revision,
            "latest_depth_time_s": self.last_depth_time, "position_error_m": position_error,
            "velocity_error_mps": velocity_error, "reference_speed_mps": speed,
            "budget_before_m": self.executed_reference_length,
        }

        def reject(reason, **details):
            self.event({**decision, **details, "outcome": reason,
                        "retained_certificate_sha256": prior["certificate_sha256"],
                        "budget_after_m": self.executed_reference_length})
            return reason

        if (position_error > self.settings["settled_error_m"]
                or velocity_error > options["maximum_velocity_error_mps"]
                or speed < options["minimum_reference_speed_mps"]
                or previous.end_s - step.time_s < options["minimum_remaining_s"]
                or not 0 <= age <= self.protocol["sensor"]["maximum_age_s"] + 1e-10):
            return reject("ACTIVE_CURVE_STATE_OR_TIMING_KEEP_PRIOR")

        deadline = started + self.sight["active_planning_budget_s"]
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
        target = self.plan.goal
        try:
            route = plan_path(self.map, previous.end_m, target,
                              {**self.protocol["planner"], "timeout_s": remaining})
        except PlanningRejected as error:
            return reject("ACTIVE_CURVE_ROUTE_REJECTED_KEEP_PRIOR", route_reason=error.reason)
        displacement = target - reference.position_ref_world_m
        distance = float(np.linalg.norm(displacement))
        decision["target_enu_m"] = target.tolist()
        if (len(route["points_enu_m"]) != 2 or distance > options["maximum_lookahead_m"]
                or displacement @ reference.velocity_ref_world_mps <= 0):
            return reject("ACTIVE_CURVE_TARGET_KEEP_PRIOR")

        limits = self.plan.limits
        first = math.ceil(max(1., distance / limits["speed_mps"]) / .25)
        for tick in range(first, first + options["maximum_duration_trials"]):
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
            curve = make_curve(reference, step.time_s, target, tick * .25)
            proof = certify_family(self.map, curve, stop_s=self.stop_s, limits=limits,
                                   depth=self.settings["certificate_subdivision_depth"],
                                   timeout_s=remaining)
            if proof["reason"] == "DYNAMIC_BOUND":
                continue
            if not proof["accepted"] or time.perf_counter() >= deadline:
                return reject("ACTIVE_CURVE_PROOF_REJECTED_KEEP_PRIOR", proof=proof)
            break
        else:
            return reject("ACTIVE_CURVE_DYNAMICS_KEEP_PRIOR")

        relative = brake_family(curve, self.stop_s) - curve.controls[:, None, :]
        stop_bound = norm_bound(relative, (3, 3))
        if stop_bound + 2 * self.protocol["tracking_budget_m"] > self.runway["stop_distance_m"]:
            return reject("ACTIVE_CURVE_STOP_DISTANCE_KEEP_PRIOR", proof=proof)
        old_charge = polygon_length(previous.controls)
        prefix = executed_prefix_length(previous, step.time_s)
        charge = polygon_length(curve.controls)
        budget = self.executed_reference_length - old_charge + prefix + charge
        if budget > self.settings["maximum_executed_path_m"]:
            return reject("ACTIVE_CURVE_PATH_BUDGET_KEEP_PRIOR")
        prepared = PreparedCurve(curve.start_s, curve.duration_s, curve.controls)
        if time.perf_counter() >= deadline:
            return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
        if self.deny_turn:
            return reject("ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR", proof=proof)
        decision.update(runway=True, reference_stop_displacement_bound_m=stop_bound)
        self._commit_active_curve(step, state, previous, route["lattice_path_enu_m"], prepared,
                                  proof, charge, budget, prefix, old_charge, decision, started)
        # The shared frame was just checked before admission. The inherited
        # monitor resumes with the next released frame.
        self.last_runway_front = self.latest_front[0].sequence
        return "ACCEPTED"
