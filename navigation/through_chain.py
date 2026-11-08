"""Two moving main segments; replace the entire reserved main/tail atomically."""

import pickle
import time
from types import SimpleNamespace

import numpy as np

from navigation.async_curve import AsyncCurveNavigator, conflicts
from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.through_live import ThroughLiveMission, ThroughLiveNavigator, WorkerAdmittedLeg
from navigation.through_runtime import ThroughRuntimePlan

MODEL = "OBSERVED_TWO_MOVING_MAINS_FULL_TAIL_REPLACEMENT_V1"


def replacement_account(plan, previous, at_s, reserved, new_charge):
    if isinstance(plan, ThroughRuntimePlan):
        if plan.current is not previous or not plan.leg.valid():
            raise ValueError("Broken retained main/tail binding")
        retired, prefix = plan.leg.charge, plan.leg.prefix_charge(at_s)
        history = plan.historical_charge
        if abs(history + retired - reserved) > 1e-10:
            raise ValueError("Broken reserved main/tail budget")
    else:
        retired = polygon_length(previous.controls)
        prefix = executed_prefix_length(previous, at_s)
        history = reserved - retired
    if history < -1e-10:
        raise ValueError("Negative executed-history budget")
    return retired, prefix, history + prefix + new_charge


class ThroughChainNavigator(ThroughLiveNavigator):
    def __init__(self, *args, chain_settings, chain_role, **kwargs):
        super().__init__(*args, **kwargs)
        self.chain_settings, self.chain_role = chain_settings, chain_role
        self.chain_defer = None

    def control(self, step, state, source):
        if self.active_splices == 0 or not isinstance(self.plan, ThroughRuntimePlan):
            return super().control(step, state, source)
        segment, reference = self.plan.at(step.time_s)
        if segment.phase != "NAVIGATE":
            return super().control(step, state, source)
        self.ingest(step, state, source)
        self.async_control_boundaries += 1
        if self.transaction is not None:
            return self._poll(step, state)
        if self.chain_role == "baseline" or self.active_splices >= 2 or self.plan.phase != "main":
            return
        if self.attempted_segment is segment:
            return
        if self.chain_defer is not None:
            waiting, began = self.chain_defer
            if waiting is not segment:
                self.chain_defer = None
            elif step.time_s - began > self.chain_settings["maximum_tracking_defer_s"] + 1e-10:
                self.event({"kind": "through_chain_defer_expired", "time_s": step.time_s,
                            "first_eligible_s": began, "reason": "BOUNDED_TRACKING_WAIT"})
                self.attempted_segment, self.chain_defer = segment, None
                return
        join_s = (step.step_index + self.async_settings["lead_physics_steps"]) * step.dt_physics_s
        target = np.array(self.async_settings["targets_enu_m"][self.active_splices])
        future = segment.evaluate(join_s)
        delta = target - future.position_ref_world_m
        if (step.time_s - segment.start_s < self.chain_settings["minimum_ownership_s"]
                or segment.end_s - join_s < self.continuous["minimum_remaining_s"]
                or np.linalg.norm(delta) > self.continuous["maximum_lookahead_m"]
                or delta @ future.velocity_ref_world_mps <= 0):
            return
        if self.chain_settings.get("maximum_tracking_defer_s") is not None:
            if not self._tracking(state, reference):
                if self.chain_defer is None:
                    self.chain_defer = segment, step.time_s
                    self.event({"kind": "through_chain_tracking_deferred", "time_s": step.time_s,
                                "reason": "TRACKING", "source": source,
                                "retained_certificate_sha256":
                                    self.active_curve_proof["certificate_sha256"],
                                "maximum_defer_s": self.chain_settings["maximum_tracking_defer_s"]})
                return
            if self.chain_defer is not None:
                self.event({"kind": "through_chain_tracking_ready", "time_s": step.time_s,
                            "first_eligible_s": self.chain_defer[1], "source": source})
                self.chain_defer = None
        # Only a real admission attempt consumes this main's opportunity. A failed
        # forward gate, worker result or activation still remains a one-shot attempt.
        self.attempted_segment = segment
        self.rolling_attempts += 1
        self.event({"kind": "through_chain_request_trigger", "time_s": step.time_s,
                    "source": "CERTIFIED_REFERENCE_ONLY", "future_start_s": join_s,
                    "target_enu_m": target.tolist(), "future_target_distance_m":
                        float(np.linalg.norm(delta)), "active_splices_before": self.active_splices})
        self._submit(step, state, segment, reference)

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
                if "service_timing" in result:
                    delivered = getattr(tx["future"], "delivery_wall", None)
                    tx["service_timing"] = {
                        **result["service_timing"], "parent_delivery_wall": delivered,
                        "owner_poll_wall": poll_started, "request_started_wall": tx["started"],
                        "worker_wall_s": result["worker_wall_s"]}
                if any(result[k] != request[k] for k in
                       ("request_id", "snapshot_sha256", "prior_sha256", "join_s")):
                    return self._reject(step, "RESULT_IDENTITY")
                if not result["accepted"]:
                    return self._reject(step, result["reason"])
                if result["proof"] != result["bundle"]["proofs"]["main"]:
                    return self._reject(step, "MAIN_PROOF_IDENTITY")
                settings = {**self.through_settings, "expected_stop_enu_m":
                            self.chain_settings["stop_points_enu_m"][self.active_splices]}
                leg = WorkerAdmittedLeg.admit(result["bundle"], request, settings, self.map)
                curve = leg.main
                old, new = previous.evaluate(curve.start_s), curve.evaluate(curve.start_s)
                if any(np.max(np.abs(getattr(old, key) - getattr(new, key))) > 1e-10 for key in
                       ("position_ref_world_m", "velocity_ref_world_mps",
                        "acceleration_ref_world_mps2")):
                    return self._reject(step, "PVA_DISCONTINUITY")
                (self.proposal_directory / (request["request_id"] + ".result.pkl")).write_bytes(
                    pickle.dumps(result, protocol=5))
                service = time.perf_counter() - tx["started"]
                if service >= self.sight["active_planning_budget_s"]:
                    return self._reject(step, "ADMISSION_DEADLINE")
                tx.update(result=result, curve=curve, through_leg=leg,
                          service_wall_s=service, armed_at_wall=tx["started"] + service)
                if "service_timing" in tx:
                    tx["service_timing"]["armed_wall"] = tx["armed_at_wall"]
                    self.event({"kind": "through_service_timing", "time_s": step.time_s,
                                "request_id": request["request_id"], **tx["service_timing"]})
                    tx["service_timing_logged"] = True
                self.event({"kind": "async_candidate_armed", "time_s": step.time_s,
                            "request_id": request["request_id"], "planning_service_wall_s": service,
                            "physics_steps_advanced": step.step_index - tx["step"],
                            "control_boundaries_advanced":
                                self.async_control_boundaries - tx["control"],
                            "future_start_s": request["join_s"]})
            except Exception as error:
                return self._reject(step, "MAIN_TAIL_ADMISSION", error=repr(error))
        batches = tx["hits"][tx.get("checked_hit_batches", 0):]
        if any(conflicts(proof, hits, self.map.radius - self.map.margin)
               for proof in tx["through_leg"].certificate["proofs"].values() for hits in batches):
            return self._reject(step, "NEW_OBSERVATION_MAIN_TAIL_CONTRADICTION")
        tx["checked_hit_batches"] = len(tx["hits"])
        if step.step_index < tx["join_step"]:
            return
        if step.step_index != tx["join_step"]:
            return self._reject(step, "MISSED_FUTURE_START")
        reference = previous.evaluate(step.time_s)
        if not self._tracking(state, reference) or not self._front_allows(
                step, reference, self.active_curve_proof):
            return self._reject(step, "ACTIVATION_STATE_OR_FORWARD_GATE")
        retired, prefix, budget = replacement_account(
            self.plan, previous, step.time_s, self.executed_reference_length,
            tx["through_leg"].charge)
        if budget > self.settings["maximum_executed_path_m"]:
            return self._reject(step, "MAIN_TAIL_PATH_BUDGET")
        service = (tx["service_wall_s"] + tx.get("monitor_wall_s", 0.)
                   + time.perf_counter() - poll_started)
        self._activate(step, state, tx, tx["through_leg"].charge, budget, prefix, retired, service)
        self.transaction = None

    def _reject(self, step, reason, **extra):
        tx = self.transaction
        if "service_timing" in tx and not tx.get("service_timing_logged", False):
            self.event({"kind": "through_service_timing", "time_s": step.time_s,
                        "request_id": tx["request"]["request_id"],
                        "admission_rejected": True, **tx["service_timing"]})
        return super()._reject(step, reason, **extra)

    def _activate(self, step, state, tx, charge, budget, prefix, old_charge, service):
        began = time.perf_counter()
        old, leg = self.plan, tx["through_leg"]
        retired_id = old.leg.certificate["certificate_sha256"] if isinstance(
            old, ThroughRuntimePlan) else None
        buffered = []
        plan = ThroughRuntimePlan(SimpleNamespace(event=buffered.append), leg,
                                  maximum_path_m=self.settings["maximum_executed_path_m"],
                                  historical_charge_m=budget - charge, maximum_time_s=old.time)
        plan.goal, plan.limits, plan.settings = old.goal, old.limits, old.settings
        plan.arrivals, plan.segments = old.arrivals, old.segments + plan.segments
        preparation = time.perf_counter() - began
        service += preparation
        if service >= self.sight["active_planning_budget_s"]:
            return self._reject(
                step, "MAIN_TAIL_ACTIVATION_SERVICE_BUDGET", planning_service_wall_s=service,
                armed_service_wall_s=tx["service_wall_s"],
                prior_monitor_wall_s=tx.get("monitor_wall_s", 0.),
                activation_preparation_wall_s=preparation,
                service_budget_s=self.sight["active_planning_budget_s"])
        AsyncCurveNavigator._activate(
            self, step, state, tx, charge, budget, prefix, old_charge, service)
        self.plan, self.through_leg, plan.nav = plan, leg, self
        self.active_curve_proof = leg.certificate["proofs"]["main"]
        for event in buffered:
            self.event(event)
        self.event({"kind": "through_bundle_committed", "time_s": step.time_s,
                    "source": self.source, "request_id": tx["request"]["request_id"],
                    "bundle": leg.certificate, "chain_ordinal": self.active_splices,
                    "planning_wall_s": service, "retired_bundle_sha256": retired_id,
                    "armed_service_wall_s": tx["service_wall_s"],
                    "prior_monitor_wall_s": tx.get("monitor_wall_s", 0.),
                    "activation_preparation_wall_s": preparation,
                    "retired_full_main_tail_charge_m": old_charge,
                    "executed_prefix_charge_m": prefix,
                    "charged_main_and_tail_m": charge, "cumulative_reference_budget_m": budget})


class ThroughChainMission(ThroughLiveMission):
    navigator_type = ThroughChainNavigator

    def __init__(self, *args, chain_settings, chain_role, **kwargs):
        if chain_role not in {"baseline", "nominal"}:
            raise ValueError("Unknown two-moving-main role")
        if (len(kwargs["async_settings"]["targets_enu_m"]) != 2
                or len(chain_settings["stop_points_enu_m"]) != 2
                or chain_settings["minimum_ownership_s"] < .01):
            raise ValueError("Invalid two-moving-main settings")
        defer = chain_settings.get("maximum_tracking_defer_s")
        if defer is not None and (not np.isfinite(defer) or defer <= 0):
            raise ValueError("Tracking defer must have a finite positive bound")
        super().__init__(*args, role="nominal", **kwargs)
        old = self.navigator
        try:
            broker = old.broker
            if chain_settings.get("paired_span_service", False):
                from navigation.through_service import PairedServiceBroker
                broker = PairedServiceBroker(broker)
            self.navigator = self.navigator_type(
                old.protocol, self.case["start_m"], self.case["goal_m"], old.source,
                old.plan.limits,
                rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
                stop_s=old.stop_s, front=old.front, sight=old.sight,
                calibration_settings=self.front_camera.config, runway=old.runway, turn=old.turn,
                async_settings=old.async_settings, through_settings=old.through_settings,
                broker=broker, chain_settings=chain_settings, chain_role=chain_role)
        except BaseException:
            old.close()
            raise
        self.navigator.map = old.map
        self.protocol["through_chain"] = {"model": MODEL, "settings": chain_settings,
                                         "role": chain_role}
        self._scene(force=True)
