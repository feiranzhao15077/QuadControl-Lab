"""Opt-in single moving endpoint, full stop tail and original estimated L1 recovery."""

import json
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from navigation.async_curve import AsyncCurveNavigator, conflicts, proof_identity
from navigation.async_curve_mission import AsyncCurveMission
from navigation.async_curve_worker import seal_protocol
from navigation.continuous_curve import polygon_length
from navigation.curve_speed import VerticalLimitedCurveCoordinator
from navigation.inertia_viewer_runtime import InertiaViewerMission
from navigation.online import NavigationRejected, OnlineReference
from navigation.runtime_curve import PreparedCurve
from navigation.through_curve import MODEL as CERTIFICATE_MODEL
from navigation.through_curve import certificate_digest, standard_stop_tail
from navigation.through_live_worker import MODEL, ThroughProposalProcess
from navigation.through_runtime import (
    ThroughRuntimeCoordinator,
    ThroughRuntimePlan,
    VerifiedThroughLeg,
)


class WorkerAdmittedLeg(VerifiedThroughLeg):
    """Same internal worker trust boundary as AsyncCurveNavigator, audited after flight."""

    @classmethod
    def admit(cls, bundle, request, settings, space):
        assert bundle["accepted"] and certificate_digest(bundle) == bundle["certificate_sha256"]
        assert bundle["model"] == CERTIFICATE_MODEL
        assert bundle["limits"] == request["limits"]
        assert bundle["tracking_budget_m"] == request["tracking_budget_m"]
        assert bundle["stop_distance_m"] == request["stop_distance_m"]
        assert bundle["split_depth"] == request["split_depth"] == 2
        assert bundle["spatial_depth"] == request["certificate_depth"]
        assert bundle["stop_duration_s"] == request["stop_s"]
        segments = []
        for key in ("main", "tail"):
            proof = bundle["proofs"][key]
            assert proof["accepted"] and proof_identity(proof) == proof["certificate_sha256"]
            assert proof["map_revision"] == request["map_revision"]
            assert proof["frame_sequences"] == request["frame_sequences"]
            assert proof["original_envelope_radius_m"] == space.radius
            assert proof["stop_duration_s"] == request["stop_s"]
            assert proof["controls_enu_m"] == bundle[key + "_controls_enu_m"]
            assert proof["start_s"] == bundle[key + "_start_s"]
            assert proof["duration_s"] == bundle[key + "_duration_s"]
            assert len(proof["span_certificates"]) == 4
            assert all(proof_identity(p) == p["certificate_sha256"]
                       for p in proof["span_certificates"])
            assert all(max(proof["motion_bounds"][k], proof["brake_family_bounds"][k]) <= v
                       for k, v in request["limits"].items())
            bound = bundle["reference_stop_displacement_bounds_m"][key]
            assert np.isfinite(bound)
            assert bound + 2 * request["tracking_budget_m"] <= request["stop_distance_m"]
            segments.append(PreparedCurve(proof["start_s"], proof["duration_s"],
                                           proof["controls_enu_m"]))
        main, tail = segments
        assert main.start_s == request["join_s"] and tail.start_s == main.end_s
        assert np.array_equal(main.end_m, request["target"])
        assert np.max(np.abs(main.derivative(main.end_s, 1)
                             - settings["terminal_velocity_mps"])) <= 1e-12
        assert np.max(np.abs(main.derivative(main.end_s, 2))) <= 1e-12
        expected = standard_stop_tail(main, request["stop_s"])
        assert tail.duration_s == expected.duration_s
        assert np.array_equal(tail.controls, expected.controls)
        assert abs(sum(polygon_length(c.controls) for c in segments)
                   - bundle["combined_control_polygon_m"]) <= 1e-12
        # No snapping: the original stop law itself must produce the declared lattice point.
        assert np.max(np.abs(tail.end_m - settings["expected_stop_enu_m"])) <= 1e-10
        leg = object.__new__(cls)
        for name, value in zip(("main", "tail", "certificate", "_verified_digest"),
                               (*segments, bundle, bundle["certificate_sha256"]), strict=True):
            object.__setattr__(leg, name, value)
        assert leg.valid()
        return leg


class ThroughLiveNavigator(AsyncCurveNavigator):
    def __init__(self, *args, through_settings, **kwargs):
        super().__init__(*args, **kwargs)
        self.through_settings = through_settings
        self.through_leg = None

    def _poll_body(self, step, state, poll_started):
        tx = self.transaction
        try:
            if tx["result"] is None and tx["future"].done() and "through_leg" not in tx:
                result = tx["future"].result(timeout=0)
                if result["accepted"]:
                    assert result["proof"] == result["bundle"]["proofs"]["main"]
                    tx["through_leg"] = WorkerAdmittedLeg.admit(
                        result["bundle"], tx["request"], self.through_settings, self.map)
            leg = tx.get("through_leg")
            if leg is not None:
                proof = leg.certificate["proofs"]["tail"]
                batches = tx["hits"][tx.get("checked_hit_batches", 0):]
                if any(conflicts(proof, h, self.map.radius - self.map.margin) for h in batches):
                    return self._reject(step, "NEW_OBSERVATION_TAIL_CONTRADICTION")
        except Exception as error:
            return self._reject(step, "MAIN_TAIL_ADMISSION", error=repr(error))
        return super()._poll_body(step, state, poll_started)

    def ingest(self, step, state, source):
        packet = self.pending
        super().ingest(step, state, source)
        if packet is not None and self.through_leg is not None:
            view = self.map.views[packet.view_index]
            hits = (view.origin + (self.map.rays[packet.hit_mask]
                                   * packet.ranges_m[packet.hit_mask, None]) @ view.rotation.T)
            if any(conflicts(proof, hits, self.map.radius - self.map.margin)
                   for proof in self.through_leg.certificate["proofs"].values()):
                raise NavigationRejected("ACTIVE_MAIN_TAIL_OBSERVATION_CONTRADICTION")

    def _activate(self, step, state, tx, charge, budget, prefix, old_charge, service):
        began = time.perf_counter()
        old = self.plan
        leg = tx["through_leg"]
        full_charge = leg.charge
        full_budget = budget - charge + full_charge
        if full_budget > self.settings["maximum_executed_path_m"]:
            return self._reject(step, "MAIN_TAIL_PATH_BUDGET")
        buffered = []
        binding = SimpleNamespace(event=buffered.append)
        plan = ThroughRuntimePlan(binding, leg,
                                  maximum_path_m=self.settings["maximum_executed_path_m"],
                                  historical_charge_m=full_budget - full_charge,
                                  maximum_time_s=old.time)
        plan.goal, plan.limits, plan.settings = old.goal, old.limits, old.settings
        plan.arrivals = old.arrivals
        plan.segments = old.segments + plan.segments
        service += time.perf_counter() - began
        if service >= self.sight["active_planning_budget_s"]:
            return self._reject(step, "MAIN_TAIL_ACTIVATION_SERVICE_BUDGET")
        # The parent emits the unchanged front-supported main commit and counters.
        super()._activate(step, state, tx, full_charge, full_budget, prefix, old_charge, service)
        self.plan, self.through_leg = plan, leg
        plan.nav = self
        self.active_curve_proof = leg.certificate["proofs"]["main"]
        for event in buffered:
            self.event(event)
        self.event({"kind": "through_bundle_committed", "time_s": step.time_s,
                    "request_id": tx["request"]["request_id"], "bundle": leg.certificate,
                    "source": self.source, "planning_wall_s": service,
                    "prior_certificate_sha256": tx["request"]["prior_sha256"],
                    "charged_main_and_tail_m": full_charge,
                    "cumulative_reference_budget_m": full_budget})

    def control(self, step, state, source):
        if isinstance(self.plan, ThroughRuntimePlan):
            _, _ = self.plan.at(step.time_s)
            if self.plan.phase == "hold":
                old = self.plan
                plan = OnlineReference(old.current.end_m, old.goal, old.settings, old.limits)
                plan.current = plan.hold = old.hold
                plan.segments, plan.arrivals, plan.time = old.segments, old.arrivals, old.time
                self.plan = plan
                point = old.leg.tail.end_m.copy()
                self.map.spheres.append((point, self.map.radius))
                self.committed_points.append(point.tolist())
                self.visits[tuple(point)] = self.visits.get(tuple(point), 0) + 1
                self.through_leg = None
                self.scene_revision += 1
                self.event({"kind": "through_tail_completed", "time_s": step.time_s,
                            "source": self.source, "stop_enu_m": point.tolist()})
        return super().control(step, state, source)


class ThroughLiveCoordinator(ThroughRuntimeCoordinator, VerticalLimitedCurveCoordinator):
    def control(self, step, state, source):
        if not self.failure and isinstance(self.nav.plan, ThroughRuntimePlan):
            current, _ = self.nav.plan.at(step.time_s)
            if current.phase == "HOVER":
                self.last_certificate = (current.end_m.copy(), current.end_m.copy())
        return super().control(step, state, source)

    def begin_stop(self, step, state, reason):
        if self.nav.transaction is not None:
            self.nav._reject(step, "MISSION_FAULT")
        return super().begin_stop(step, state, reason)


class ThroughLiveMission(AsyncCurveMission):
    def __init__(self, *args, async_settings, through_settings, role):
        InertiaViewerMission.__init__(self, *args)
        old = self.navigator
        broker = ThroughProposalProcess(warm_protocol=seal_protocol(old.protocol),
                                        terminal_velocity=through_settings["terminal_velocity_mps"])
        try:
            self.navigator = ThroughLiveNavigator(
                old.protocol, self.case["start_m"], self.case["goal_m"], old.source,
                old.plan.limits,
                rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
                stop_s=old.stop_s, front=old.front, sight=old.sight,
                calibration_settings=self.front_camera.config, runway=old.runway, turn=old.turn,
                async_settings=async_settings, through_settings=through_settings,
                role=role if role in {"reject", "late"} else "nominal", broker=broker)
        except BaseException:
            broker.close()
            raise
        self.navigator.map = old.map
        self.through_role, self.async_role = role, "nominal"
        self.protocol["through_live"] = {"model": MODEL, "settings": through_settings,
                                        "async_settings": async_settings, "role": role}
        self.protocol["ground_attitude_execution"] = "EXPLICIT_UNIT_ATTITUDE_GROUND_VIEW_V1"
        self._scene(force=True)

    def open(self, path, event):
        super().open(path, event)
        self.through_reference_log = (path / "through-reference.jsonl").open("x", encoding="utf-8")
        self.streams.append(self.through_reference_log)

    def transform_reference(self, step, reference):
        command = super().transform_reference(step, reference)
        plan = self.navigator.plan
        if isinstance(plan, ThroughRuntimePlan) and not self.coordinator.failure:
            self.through_reference_log.write(json.dumps({
                "time_s": step.time_s, "phase": plan.phase, "source": "SELECTED_REFERENCE",
                "position_m": reference.position_ref_world_m.tolist(),
                "velocity_mps": reference.velocity_ref_world_mps.tolist(),
                "acceleration_mps2": reference.acceleration_ref_world_mps2.tolist(),
                "controller_feedforward_acceleration_mps2":
                    command.acceleration_ref_world_mps2.tolist(),
                "certificate_sha256": self.navigator.active_curve_proof["certificate_sha256"],
            }) + "\n")
        return command

    def reference(self, initial_position, base):
        ground = base["ground"]
        self.coordinator = ThroughLiveCoordinator(
            self.navigator, self.protocol["mission"], initial_position,
            ground["height_m"] + ground["leg_height_m"] - .02,
            self.protocol["vertical_reference_limits"])
        return self.coordinator.reference

    def transform_depth(self, step, packet):
        nav = self.navigator
        if (self.through_role == "stale_tail" and isinstance(nav.plan, ThroughRuntimePlan)
                and step.time_s >= nav.plan.leg.tail.start_s
                + nav.through_settings["tail_fault_delay_s"]):
            if self.fault_at is None:
                self.fault_at = step.time_s
                nav.event({"kind": "through_tail_depth_fault", "time_s": step.time_s,
                           "tail_certificate_sha256":
                               nav.plan.leg.certificate["proofs"]["tail"]["certificate_sha256"]})
            return replace(packet, timestamp_s=packet.timestamp_s - .15)
        return super().transform_depth(step, packet)
