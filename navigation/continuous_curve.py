"""Bounded rolling replanning from an active curve with transactional admission."""

import json
import math
import time
from dataclasses import replace

import numpy as np

from navigation.curve_certificate import (
    CurveSegment, brake_family, certify_family, family_bounds, make_curve,
)
from navigation.curve_mission import CurveMission
from navigation.curve_navigation import CurveNavigator
from navigation.online import NavigationRejected
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.rolling_forest import ROOT

SPEC = ROOT / "configs/autonomy/continuous_curve_v1.json"
MODEL = "OBSERVED_CURVE_TO_CURVE_ROLLING_V1"


def polygon_length(controls):
    return float(np.linalg.norm(np.diff(controls, axis=0), axis=1).sum())


def executed_prefix_length(curve, at_s):
    """Conservative length of the executed prefix from its left de Casteljau polygon."""
    u = (at_s - curve.start_s) / curve.duration_s
    if not 0 <= u <= 1:
        raise ValueError("Prefix end must be on the curve")
    work = curve.controls
    left = [work[0]]
    while len(work) > 1:
        work = (1 - u) * work[:-1] + u * work[1:]
        left.append(work[0])
    return polygon_length(left)


class ContinuousCurveNavigator(CurveNavigator):
    def __init__(self, *args, settings, stop_s, role, **kwargs):
        super().__init__(*args, **kwargs)
        self.continuous = settings
        self.stop_s = stop_s
        self.role = role
        self.timeout_injected = False
        self.active_splices = self.chain = self.maximum_chain = 0

    def ingest(self, step, state, source):
        packet = self.pending
        super().ingest(step, state, source)
        segment, proof = self.plan.current, self.active_curve_proof
        if (packet is None or not isinstance(segment, CurveSegment) or proof is None
                or step.time_s >= segment.end_s - 1e-10):
            return
        view = self.map.views[packet.view_index]
        hits = view.origin + (
            self.map.rays[packet.hit_mask] * packet.ranges_m[packet.hit_mask, None]
        ) @ view.rotation.T
        gap = np.maximum(np.maximum(proof["center_low_enu_m"] - hits,
                                    hits - proof["center_high_enu_m"]), 0.)
        if np.any(np.linalg.norm(gap, axis=1) < self.map.radius - self.map.margin - 1e-6):
            # Contradicted free space is also unavailable to the stop guard.
            self.active_curve_proof = None
            raise NavigationRejected("ACTIVE_CURVE_OBSERVATION_CONTRADICTION")

    def _try_roll(self, step, state, previous, reference, started):
        if not isinstance(previous, CurveSegment):
            commits = self.curve_commits
            reason = super()._try_roll(step, state, previous, reference, started)
            if self.curve_commits > commits:
                self.chain = 0
            return reason

        prior = self.active_curve_proof
        if (prior is None or not prior["accepted"] or prior["start_s"] != previous.start_s
                or prior["duration_s"] != previous.duration_s or prior["stop_duration_s"] != self.stop_s
                or not np.array_equal(prior["controls_enu_m"], previous.controls)):
            # A broken binding is an invariant fault, not an optional proposal rejection.
            raise NavigationRejected("ACTIVE_CURVE_CERTIFICATE_MISSING")
        return self._extend_curve(step, state, previous, reference, prior, started)

    def _extend_curve(self, step, state, previous, reference, prior, started):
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
            "latest_depth_time_s": self.last_depth_time,
            "position_error_m": position_error, "velocity_error_mps": velocity_error,
            "reference_speed_mps": speed, "budget_before_m": self.executed_reference_length,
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

        timeout = self.protocol["planner"]["timeout_s"]
        deadline = started + timeout
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
        try:
            path = plan_path(self.map, previous.end_m, self.plan.goal,
                             {**self.protocol["planner"], "timeout_s": remaining})[
                                 "lattice_path_enu_m"]
        except PlanningRejected as error:
            return reject("ACTIVE_CURVE_ROUTE_REJECTED_KEEP_PRIOR", route_reason=error.reason)
        if len(path) < 2:
            return reject("ACTIVE_CURVE_NO_NEXT_LEG_KEEP_PRIOR")
        target = np.array(path[1], dtype=float)
        displacement = target - reference.position_ref_world_m
        distance = float(np.linalg.norm(displacement))
        decision["target_enu_m"] = target.tolist()
        if (distance > options["maximum_lookahead_m"]
                or displacement @ reference.velocity_ref_world_mps <= 0
                or (self.visits.get(tuple(target), 0) and not np.array_equal(target, self.plan.goal))):
            return reject("ACTIVE_CURVE_TARGET_KEEP_PRIOR")

        limits = {key: self.plan.limits[key] for key in ("speed_mps", "acceleration_mps2", "jerk_mps3")}
        old_charge = polygon_length(previous.controls)
        prefix = executed_prefix_length(previous, step.time_s)
        first = math.ceil(max(1., distance / limits["speed_mps"]) / .25)
        for tick in range(first, first + options["maximum_duration_trials"]):
            if time.perf_counter() >= deadline:
                return reject("ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR")
            curve = make_curve(reference, step.time_s, target, tick * .25)
            motion = curve.motion_bounds()
            braking = family_bounds(brake_family(curve, self.stop_s), self.stop_s)
            if any(max(motion[key], braking[key]) > limits[key] for key in limits):
                continue
            charge = polygon_length(curve.controls)
            budget = self.executed_reference_length - old_charge + prefix + charge
            if budget > self.settings["maximum_executed_path_m"]:
                return reject("ACTIVE_CURVE_PATH_BUDGET_KEEP_PRIOR")
            injected_timeout = self.role == "fallback" and not self.timeout_injected
            if injected_timeout:
                self.timeout_injected = True
            proof = certify_family(
                self.map, curve, stop_s=self.stop_s, limits=limits,
                depth=self.settings["certificate_subdivision_depth"],
                timeout_s=0. if injected_timeout else max(0., deadline - time.perf_counter()),
            )
            if not proof["accepted"] or time.perf_counter() >= deadline:
                return reject("ACTIVE_CURVE_PROOF_REJECTED_KEEP_PRIOR", proof=proof,
                              injected_timeout=injected_timeout)
            if self.role == "fallback":
                return reject("ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR", proof=proof)

            self._commit_active_curve(step, state, previous, path, curve, proof, charge, budget,
                                      prefix, old_charge, decision, started)
            return "ACCEPTED"
        return reject("ACTIVE_CURVE_DYNAMICS_KEEP_PRIOR")

    def _commit_active_curve(self, step, state, previous, path, curve, proof, charge, budget,
                             prefix, old_charge, decision, started):
        target = curve.end_m
        hold = Segment(curve.end_s, self.plan.time, target.copy(), target.copy(), "HOVER")
        self.plan.current, self.plan.hold, self.active_curve_proof = curve, hold, proof
        self.plan.segments.extend([curve, hold])
        if np.array_equal(target, self.plan.goal):
            self.plan.arrivals[0] = (curve.end_s + self.settings["minimum_hold_s"], target.copy())
        self.map.certified_capsules.append((curve.start_m.copy(), target.copy()))
        self.map.spheres.append((target.copy(), self.map.radius))
        self.committed_points.append(target.tolist())
        self.visits[tuple(target)] = self.visits.get(tuple(target), 0) + 1
        self.executed_reference_length = budget
        self.plans += 1
        self.replans += 1
        self.rolling_commits += 1
        self.curve_commits += 1
        self.active_splices += 1
        self.chain += 1
        self.maximum_chain = max(self.maximum_chain, self.chain)
        if self.map.revision > self.map_revision_at_plan and path != self.remaining_route:
            self.observation_path_changes += 1
        self.map_revision_at_plan = self.map.revision
        self.remaining_route = path[1:]
        self.scene_revision += 1
        self.settled, self.status = 0., "NAVIGATE"
        wall = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
        self.event({**decision, "kind": "curve_plan_committed", "proof": proof,
                    "bypassed_stop_enu_m": previous.end_m.tolist(),
                    "replaced_full_curve_charge_m": old_charge, "executed_prefix_charge_m": prefix,
                    "charged_control_polygon_m": charge, "cumulative_reference_budget_m": budget,
                    "accepted_position_enu_m": state.position_world_m.tolist(),
                    "planning_wall_s": wall, "derived_chord_certificate": True})

    def report(self):
        result = super().report()
        result["rolling"].update(
            model=MODEL, active_curve_splices=self.active_splices,
            maximum_consecutive_active_splices=self.maximum_chain,
            scope="BOUNDED_ACTIVE_CURVE_REPLANNING_FROM_CURRENT_PVA",
            budget_policy="RETAIN_EXECUTED_PREFIX_BOUND_RESERVE_FULL_NEW_CURVE",
        )
        return result


class ContinuousCurveMission(CurveMission):
    def __init__(self, spec, role):
        if role not in spec["roles"]:
            raise ValueError("Unknown continuous curve flight role")
        super().__init__("nominal")
        route = spec["route"]
        if (self.case["start_m"] != route["start_enu_m"]
                or self.case["goal_m"] != route["goal_enu_m"]
                or self.protocol["measurement_noise"]["seed"] != route["noise_seed"]):
            raise ValueError("Continuous curve route differs from the declared nominal L2 case")
        self.protocol["protocol_id"] = spec["protocol_id"]
        self.protocol["curve_experiment"] = {"role": role, "settings": spec["settings"]}
        old = self.navigator
        self.navigator = ContinuousCurveNavigator(
            old.protocol, self.case["start_m"], self.case["goal_m"], old.source, old.plan.limits,
            rolling=old.rolling, curve_settings=old.curve_settings, settings=spec["settings"],
            stop_s=self.protocol["mission"]["stop_duration_s"], role=role,
        )
        self.role = role
        self._scene(force=True)

    def transform_depth(self, step, packet):
        options = self.navigator.continuous
        if (self.role == "stale_depth"
                and self.navigator.maximum_chain >= options["fault_after_consecutive_active_splices"]):
            if self.fault_at is None:
                self.fault_at = step.time_s + options["fault_delay_s"]
            if step.time_s >= self.fault_at - 1e-10:
                self._injected(step, "STALE_DEPTH_AFTER_CURVE_REPLACEMENT")
                return replace(packet, timestamp_s=packet.timestamp_s - .15)
        return packet
