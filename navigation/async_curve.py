"""Future-join transactions while the owner continues its certified reference."""

import hashlib
import json
import pickle
import time
import uuid

import numpy as np

from navigation.async_curve_worker import ProposalProcess, capture_map, seal_protocol
from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.curve_certificate import CurveSegment
from navigation.curve_viewer_runtime import ViewerRunwayNavigator
from navigation.online import NavigationRejected, ObservedNavigator
from navigation.reference import Segment
from navigation.runtime_curve import PreparedCurve


def proof_identity(proof):
    value = {k: v for k, v in proof.items() if k not in {"wall_s", "certificate_sha256"}}
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def conflicts(proof, hits, radius):
    for part in proof.get("span_certificates", [proof]):
        gap = np.maximum(
            np.maximum(
                np.array(part["center_low_enu_m"]) - hits,
                hits - np.array(part["center_high_enu_m"]),
            ),
            0.0,
        )
        if np.any(np.linalg.norm(gap, axis=1) < radius - 1e-6):
            return True
    return False


class AsyncCurveNavigator(ViewerRunwayNavigator):
    def __init__(self, *args, async_settings, role="nominal", broker=None, **kwargs):
        # The inherited role remains nominal; fault injection here affects proposals only.
        super().__init__(*args, role="nominal", **kwargs)
        self.async_settings, self.async_role = async_settings, role
        if (
            type(async_settings["lead_physics_steps"]) is not int
            or async_settings["lead_physics_steps"] <= 0
            or async_settings["lead_physics_steps"] % 10
        ):
            raise ValueError("Future join must align to a later control boundary")
        self.broker = (
            broker
            if broker is not None
            else ProposalProcess(
                parallel_spans=async_settings.get("parallel_spans", False),
                warm_protocol=seal_protocol(self.protocol),
            )
        )
        self.transaction = None
        self.proposal_directory = None
        self.async_requests = self.async_rejections = 0
        self.async_control_boundaries = 0

    def close(self):
        self.broker.close()

    def _launch(self, step, start, state):
        # This initial certified curve is also counted among rolling commits.
        self.rolling_attempts += 1
        return super()._launch(step, start, state)

    def _replan(self, step, start, state):
        if self.runway_started:
            limits = self.plan.limits
            self.plan.limits = self.runway["entry_reference_limits"]
            try:
                return ObservedNavigator._replan(self, step, start, state)
            finally:
                self.plan.limits = limits
        return super()._replan(step, start, state)

    def ingest(self, step, state, source):
        packet = self.pending
        super().ingest(step, state, source)
        if packet is not None and self.transaction is not None:
            view = self.map.views[packet.view_index]
            hits = (
                view.origin
                + (self.map.rays[packet.hit_mask] * packet.ranges_m[packet.hit_mask, None])
                @ view.rotation.T
            )
            self.transaction["hits"].append(hits)

    def control(self, step, state, source):
        segment, reference = self.plan.at(step.time_s)
        if segment.phase != "NAVIGATE":
            if self.transaction is not None:
                self._reject(step, "PRIOR_SEGMENT_FINISHED")
            return super().control(step, state, source)
        self.ingest(step, state, source)
        self.async_control_boundaries += 1
        if self.transaction is not None:
            self._poll(step, state)
            return
        if self.async_role == "disabled" or not isinstance(segment, CurveSegment):
            return
        if self.active_splices >= len(self.async_settings["targets_enu_m"]):
            return
        fraction = (
            self.rolling["splice_fraction"]
            if not self.active_splices
            else self.async_settings["splice_fraction"]
        )
        if (
            step.time_s - segment.start_s
        ) / segment.duration_s < fraction or self.attempted_segment is segment:
            return
        self.attempted_segment = segment
        self.rolling_attempts += 1
        self._submit(step, state, segment, reference)

    def _binding(self, previous, identity):
        proof = self.active_curve_proof
        return (
            self.plan.current is previous
            and proof is not None
            and proof["accepted"]
            and proof["certificate_sha256"] == identity
            and proof["start_s"] == previous.start_s
            and proof["duration_s"] == previous.duration_s
            and proof["stop_duration_s"] == self.stop_s
            and np.array_equal(proof["controls_enu_m"], previous.controls)
        )

    def _submit(self, step, state, previous, reference):
        prior = self.active_curve_proof
        if prior is None or not self._binding(previous, prior["certificate_sha256"]):
            raise NavigationRejected("ACTIVE_CURVE_CERTIFICATE_MISSING")
        if not self._tracking(state, reference):
            self.event(
                {
                    "kind": "async_precondition_denied",
                    "time_s": step.time_s,
                    "reason": "TRACKING",
                    "retained_certificate_sha256": prior["certificate_sha256"],
                }
            )
            return
        if not self._front_allows(step, reference, prior):
            self.event(
                {
                    "kind": "async_precondition_denied",
                    "time_s": step.time_s,
                    "reason": "FORWARD_PROBE",
                    "retained_certificate_sha256": prior["certificate_sha256"],
                }
            )
            return
        join_step = step.step_index + self.async_settings["lead_physics_steps"]
        join_s = join_step * step.dt_physics_s
        if previous.end_s - join_s < self.continuous["minimum_remaining_s"]:
            return
        started = time.perf_counter()
        data = capture_map(self.map, self.protocol)
        identity = uuid.uuid4().hex
        request = {
            "request_id": identity,
            "estimated_state": state.as_vector().tolist(),
            "estimated_time_s": step.time_s,
            "map_bytes": data,
            "snapshot_sha256": hashlib.sha256(data).hexdigest(),
            "map_revision": self.map.revision,
            "frame_sequences": [v.packet.sequence for v in self.map.evidence_views],
            "prior_sha256": prior["certificate_sha256"],
            "join_s": join_s,
            "previous": {
                "start_s": previous.start_s,
                "duration_s": previous.duration_s,
                "controls": previous.controls,
            },
            "target": self.async_settings["targets_enu_m"][self.active_splices],
            "limits": self.plan.limits,
            "stop_s": self.stop_s,
            "tracking_budget_m": self.protocol["tracking_budget_m"],
            "stop_distance_m": self.runway["stop_distance_m"],
            "maximum_lookahead_m": self.continuous["maximum_lookahead_m"],
            "duration_trials": self.continuous["maximum_duration_trials"],
            "certificate_depth": self.settings["certificate_subdivision_depth"],
            "split_depth": self.turn["turn_split_depth"],
            "planner": self.protocol["planner"],
            "deadline_wall": started + self.sight["active_planning_budget_s"],
            "test_delay_s": self.async_settings["late_worker_delay_s"]
            if self.async_role == "late"
            else 0.0,
        }
        filename = identity + ".request.pkl"
        raw = pickle.dumps(request, protocol=5)
        (self.proposal_directory / filename).write_bytes(raw)
        self.transaction = {
            "request": request,
            "previous": previous,
            "started": started,
            "step": step.step_index,
            "control": self.async_control_boundaries,
            "hits": [],
            "result": None,
            "join_step": join_step,
        }
        self.async_requests += 1
        self.event(
            {
                "kind": "async_request",
                "time_s": step.time_s,
                "request_step": step.step_index,
                "request_id": identity,
                "snapshot_sha256": request["snapshot_sha256"],
                "request_sha256": hashlib.sha256(raw).hexdigest(),
                "request_file": filename,
                "source": "ESTIMATED",
                "prior_certificate_sha256": prior["certificate_sha256"],
                "future_start_s": join_s,
                "map_revision": self.map.revision,
            }
        )
        try:
            self.transaction["future"] = self.broker.submit(raw)
        except Exception as error:
            self._reject(step, "SUBMIT_ERROR", error=repr(error))

    def _tracking(self, state, reference):
        return (
            np.linalg.norm(state.position_world_m - reference.position_ref_world_m)
            <= self.settings["settled_error_m"]
            and np.linalg.norm(state.velocity_world_mps - reference.velocity_ref_world_mps)
            <= self.continuous["maximum_velocity_error_mps"]
            and np.linalg.norm(reference.velocity_ref_world_mps)
            >= self.continuous["minimum_reference_speed_mps"]
        )

    def _reject(self, step, reason, **extra):
        tx = self.transaction
        self.event(
            {
                "kind": "async_rejected",
                "time_s": step.time_s,
                "request_id": tx["request"]["request_id"],
                "reason": reason,
                "retained_certificate_sha256": self.active_curve_proof["certificate_sha256"]
                if self.active_curve_proof
                else None,
                "physics_steps_advanced": step.step_index - tx["step"],
                **extra,
            }
        )
        self.async_rejections += 1
        self.transaction = None

    def _poll(self, step, state):
        tx = self.transaction
        was_armed = tx["result"] is not None
        started = time.perf_counter()
        try:
            return self._poll_body(step, state, started)
        finally:
            if was_armed:
                tx["monitor_wall_s"] = tx.get("monitor_wall_s", 0.0) + time.perf_counter() - started
            elif tx["result"] is not None and "armed_at_wall" in tx:
                tx["monitor_wall_s"] = time.perf_counter() - tx["armed_at_wall"]

    def _poll_body(self, step, state, poll_started):
        tx = self.transaction
        request, previous = tx["request"], tx["previous"]
        if not self._binding(previous, request["prior_sha256"]):
            return self._reject(step, "PRIOR_BINDING_CHANGED")
        if tx["result"] is None:
            if step.step_index >= tx["join_step"]:
                return self._reject(step, "MISSED_FUTURE_START")
            if time.perf_counter() >= request["deadline_wall"]:
                return self._reject(step, "RESULT_DEADLINE")
            if not tx["future"].done():
                return
            try:
                result = tx["future"].result(timeout=0)
                for key in ("request_id", "snapshot_sha256", "prior_sha256", "join_s"):
                    if result[key] != request[key]:
                        return self._reject(step, "RESULT_IDENTITY")
                if not result["accepted"]:
                    return self._reject(step, result["reason"])
                proof = result["proof"]
                if (
                    not proof["accepted"]
                    or proof_identity(proof) != proof["certificate_sha256"]
                    or proof["start_s"] != request["join_s"]
                    or proof["stop_duration_s"] != self.stop_s
                    or proof["map_revision"] != request["map_revision"]
                    or proof["frame_sequences"] != request["frame_sequences"]
                    or proof["original_envelope_radius_m"] != self.map.radius
                    or any(
                        max(proof["motion_bounds"][key], proof["brake_family_bounds"][key]) > limit
                        for key, limit in self.plan.limits.items()
                    )
                    or not np.array_equal(proof["controls_enu_m"][-1], request["target"])
                    or not np.isfinite(result["stop_bound_m"])
                    or result["stop_bound_m"] + 2 * self.protocol["tracking_budget_m"]
                    > self.runway["stop_distance_m"]
                ):
                    return self._reject(step, "PROOF_IDENTITY")
                curve = PreparedCurve(
                    proof["start_s"], proof["duration_s"], proof["controls_enu_m"]
                )
                old, new = previous.evaluate(curve.start_s), curve.evaluate(curve.start_s)
                if any(
                    np.max(np.abs(getattr(old, name) - getattr(new, name))) > 1e-10
                    for name in (
                        "position_ref_world_m",
                        "velocity_ref_world_mps",
                        "acceleration_ref_world_mps2",
                    )
                ):
                    return self._reject(step, "PVA_DISCONTINUITY")
                (self.proposal_directory / (request["request_id"] + ".result.pkl")).write_bytes(
                    pickle.dumps(result, protocol=5)
                )
                if self.async_role == "reject":
                    return self._reject(step, "INJECTED_ADMISSION_DENIAL")
                service = time.perf_counter() - tx["started"]
                if service >= self.sight["active_planning_budget_s"]:
                    return self._reject(step, "ADMISSION_DEADLINE")
                tx.update(
                    result=result,
                    curve=curve,
                    service_wall_s=service,
                    armed_at_wall=tx["started"] + service,
                )
                self.event(
                    {
                        "kind": "async_candidate_armed",
                        "time_s": step.time_s,
                        "request_id": request["request_id"],
                        "planning_service_wall_s": service,
                        "physics_steps_advanced": step.step_index - tx["step"],
                        "control_boundaries_advanced": self.async_control_boundaries
                        - tx["control"],
                        "future_start_s": request["join_s"],
                    }
                )
            except Exception as error:
                return self._reject(step, "RESULT_ERROR", error=repr(error))
        proof = tx["result"]["proof"]
        new_hits = tx["hits"][tx.get("checked_hit_batches", 0) :]
        if any(conflicts(proof, hits, self.map.radius - self.map.margin) for hits in new_hits):
            return self._reject(step, "NEW_OBSERVATION_CONTRADICTION")
        tx["checked_hit_batches"] = len(tx["hits"])
        if step.step_index < tx["join_step"]:
            return
        if step.step_index != tx["join_step"]:
            return self._reject(step, "MISSED_FUTURE_START")
        reference = previous.evaluate(step.time_s)
        if not self._tracking(state, reference) or not self._front_allows(
            step, reference, self.active_curve_proof
        ):
            return self._reject(step, "ACTIVATION_STATE_OR_FORWARD_GATE")
        curve = tx["curve"]
        old_charge = polygon_length(previous.controls)
        prefix = executed_prefix_length(previous, step.time_s)
        charge = polygon_length(curve.controls)
        budget = self.executed_reference_length - old_charge + prefix + charge
        if budget > self.settings["maximum_executed_path_m"]:
            return self._reject(step, "PATH_BUDGET")
        service = (
            tx["service_wall_s"]
            + tx.get("monitor_wall_s", 0.0)
            + time.perf_counter()
            - poll_started
        )
        if service >= self.sight["active_planning_budget_s"]:
            return self._reject(step, "ACTIVATION_SERVICE_BUDGET")
        self._activate(step, state, tx, charge, budget, prefix, old_charge, service)
        self.transaction = None

    def _activate(self, step, state, tx, charge, budget, prefix, old_charge, service):
        curve, proof = tx["curve"], tx["result"]["proof"]
        previous, request = tx["previous"], tx["request"]
        self.plan.current, self.active_curve_proof = curve, proof
        self.plan.hold = Segment(
            curve.end_s, self.plan.time, curve.end_m.copy(), curve.end_m.copy(), "HOVER"
        )
        self.plan.segments.extend((curve, self.plan.hold))
        # Only the endpoint ball follows from the swept proof. Never claim the curved chord is free.
        self.map.spheres.append((curve.end_m.copy(), self.map.radius))
        self.committed_points.append(curve.end_m.tolist())
        self.visits[tuple(curve.end_m)] = self.visits.get(tuple(curve.end_m), 0) + 1
        self.executed_reference_length = budget
        self.plans += 1
        self.replans += 1
        self.rolling_commits += 1
        self.curve_commits += 1
        self.active_splices += 1
        self.chain += 1
        self.maximum_chain = max(self.maximum_chain, self.chain)
        self.remaining_route = tx["result"]["path"][1:]
        self.map_revision_at_plan = self.map.revision
        self.scene_revision += 1
        self.settled, self.status = 0.0, "NAVIGATE"
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, service)
        self.event(
            {
                "kind": "curve_plan_committed",
                "async": True,
                "time_s": step.time_s,
                "request_id": request["request_id"],
                "source": self.source,
                "proof": proof,
                "prior_certificate_sha256": request["prior_sha256"],
                "prior_start_s": previous.start_s,
                "prior_end_s": previous.end_s,
                "snapshot_sha256": request["snapshot_sha256"],
                "bypassed_stop_enu_m": previous.end_m.tolist(),
                "replaced_full_curve_charge_m": old_charge,
                "executed_prefix_charge_m": prefix,
                "charged_control_polygon_m": charge,
                "cumulative_reference_budget_m": budget,
                "accepted_position_enu_m": state.position_world_m.tolist(),
                "map_revision": self.map.revision,
                "planning_wall_s": service,
                "request_to_activation_wall_s": time.perf_counter() - tx["started"],
                "physics_steps_advanced": step.step_index - tx["step"],
                "derived_chord_certificate": False,
            }
        )

    def report(self):
        return {
            **super().report(),
            "async_planning": {
                "requests": self.async_requests,
                "rejections": self.async_rejections,
                "commits": self.active_splices,
            },
        }
