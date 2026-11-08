"""Compose the existing continuous curve, depth and stop stack for a speed tier."""

from collections import deque
from dataclasses import replace
from math import hypot

import numpy as np

from navigation.braking_sight import LimitedFrontCamera
from navigation.curve_certificate import CurveSegment
from navigation.curve_mission import CurveCoordinator, CurveMission
from navigation.curve_runway import RunwayCurveNavigator
from navigation.curve_runway_limited import LimitedRunwayTurnNavigator
from navigation.curve_runway_turn import RunwayTurnNavigator
from navigation.curve_runway_sparse import SparseRunwayTurnNavigator
from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.forward_curve import SOURCE, ForwardCurveMission
from navigation.full_mission import FullMission
from navigation.guarded_forest_development import configuration
from navigation.mission import StopSegment
from navigation.online import NavigationRejected
from navigation.runtime_curve import PreparedCurveNavigator
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL, ScreenedContinuousAudit
from navigation.screened_depth import ScreenedDepth
from navigation.screened_observed_map import ScreenedObservedMap
from navigation.tracking_retry import TrackingRetryNavigator


class VerticalLimitedCurveCoordinator(CurveCoordinator):
    def __init__(self, navigator, settings, initial, ground_target, vertical_limits):
        super().__init__(navigator, settings, initial, ground_target)
        self.vertical_limits = vertical_limits

    def _move(self, step, target, phase):
        # The inherited move constructs a single certified vertical reference.
        plan = self.nav.plan
        cruise_limits = plan.limits
        plan.limits = self.vertical_limits
        try:
            super()._move(step, target, phase)
        finally:
            plan.limits = cruise_limits

    def begin_stop(self, step, state, reason):
        current, reference = self.reference.at(step.time_s)
        proof = self.nav.active_curve_proof
        if isinstance(current, CurveSegment) and proof and "span_certificates" in proof:
            stop = StopSegment.from_reference(step.time_s, self.settings["stop_duration_s"], reference)
            covering = any(
                part["accepted"] and part["start_s"] - 1e-10 <= step.time_s
                <= part["start_s"] + part["duration_s"] + 1e-10
                and np.all(stop.points >= part["center_low_enu_m"])
                and np.all(stop.points <= part["center_high_enu_m"])
                for part in proof["span_certificates"]
            )
            if not covering:
                self.terminate(step, reason + ": STOP_OUTSIDE_RUNWAY_SPAN")
        return super().begin_stop(step, state, reason)


class SpeedCurveMission(ForwardCurveMission):
    def __init__(self, tier, task, base, continuous, sight, *, fixture_case=None):
        _, _, protocol, case = configuration(tier["base_case_id"])
        case = {**case, "id": task["id"]}
        if task["layout"] == "fixture":
            if fixture_case is None or tier.get("runway") is not None:
                raise ValueError("Explicit scene fixture requires generic observed planning")
            case = {**fixture_case, "id": task["id"]}
        elif fixture_case is not None:
            raise ValueError("Fixture geometry requires an explicit fixture layout")
        elif task["layout"] == "open":
            case.update(start_m=tier["open_start_enu_m"],
                        goal_m=task.get("goal_enu_m", tier["open_goal_enu_m"]), obstacles=[])
        elif task["layout"] == "sparse":
            if "turn_split_depth" in tier.get("runway_turn", {}):
                case["start_m"] = tier["sparse_start_enu_m"]
        else:
            raise ValueError("Unknown speed-tier layout")
        protocol["reference_limit_overrides"]["speed_mps"] = tier["reference_speed_mps"]
        protocol["reference_limit_overrides"].update(tier.get("reference_dynamics_overrides", {}))
        if "maximum_physical_speed_mps" in tier:
            protocol["flight_gate_overrides"]["maximum_speed_mps"] = tier["maximum_physical_speed_mps"]
        self.fault_trigger_speed = task.get("fault_trigger_estimated_speed_mps")
        self.horizontal_feedforward = tier.get("horizontal_feedforward")
        if self.horizontal_feedforward is not None:
            protocol["horizontal_feedforward"] = self.horizontal_feedforward
        if "vertical_reference_limits" in tier:
            protocol["vertical_reference_limits"] = tier["vertical_reference_limits"]
        if "horizontal_tracking_gains" in tier:
            protocol["horizontal_tracking_gains"] = tier["horizontal_tracking_gains"]
        runway = tier.get("runway")
        sparse_turn = False
        if runway is not None:
            sparse_turn = task["layout"] == "sparse" and "turn_split_depth" in tier.get("runway_turn", {})
            if (task["layout"] != "open" and not sparse_turn) or "tracking_retry" in tier:
                raise ValueError("The runway envelope requires a declared fixture")
            protocol["runway"] = runway
            protocol["sensor"]["range_m"] = runway["sensor_range_m"]
            if "scan_resolution" in runway:
                protocol["sensor"].update(runway["scan_resolution"])
            for key in ("stop_duration_s", "stop_distance_m", "stop_deadline_s"):
                protocol["mission"][key] = runway[key]
            protocol["flight_gate_overrides"]["reference_speed_mps"] = tier["reference_speed_mps"]
        if task["layout"] == "fixture":
            protocol["sensor"]["range_m"] = tier["fixture_sensor_range_m"]
        protocol.update(protocol_id=tier["protocol_id"], reachable=[case], curve_speed_experiment=task)
        if task["layout"] in {"open", "fixture"}:
            FullMission.__init__(self, case, protocol, True, base)
        else:
            forest, _, _ = forest_configuration(protocol["guarded_forest"]["level"])
            ForestMission.__init__(self, forest, protocol, case, True, base)

        self.role = "stale_depth" if task["inject_stale_depth"] else "nominal"
        self.fault_at = None
        camera_role = sight["roles"]["sight_nominal"]
        self.front = sight["front"]
        if runway is not None:
            self.front = {**self.front, "camera": {**self.front["camera"], "range_m": runway["sensor_range_m"]}}
        elif task["layout"] == "fixture":
            self.front = {**self.front, "camera": {**self.front["camera"],
                          "range_m": tier["fixture_sensor_range_m"]}}
        self.delay_s = camera_role["transport_delay_s"]
        self.stride = round(self.front["period_s"] / .001)
        if abs(self.stride * .001 - self.front["period_s"]) > 1e-12:
            raise ValueError("Forward period must align with the fixed plant step")
        sensor, extension = protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
        self.front_camera = LimitedFrontCamera(self.world, sensor, extension, self.front,
                                               free_radius_cap_m=camera_role["free_radius_cap_m"])
        if self.front_camera.config["range_m"] != sensor["range_m"]:
            raise ValueError("Forward and scanning camera range must share the pose margin")
        self.front_camera.sensor = ScreenedDepth(self.world, self.front_camera.config, extension)
        self.depth_sensor = ScreenedDepth(self.world, sensor, extension)
        self.front_pending, self.front_in_flight = None, deque()
        self.audit = ScreenedContinuousAudit(self.world)
        old = self.navigator
        retry = tier.get("tracking_retry")
        navigator_class, options = PreparedCurveNavigator, {}
        if retry is not None:
            navigator_class, options = TrackingRetryNavigator, {"tracking_retry": retry}
            protocol["tracking_retry"] = retry
        elif runway is not None:
            navigator_class, options = RunwayCurveNavigator, {"runway": runway}
        continuous_settings = continuous["settings"]
        if turn := tier.get("runway_turn"):
            if runway is None or ("split_depth" in turn and "vertical_reference_limits" not in tier):
                raise ValueError("A runway turn requires the open runway envelope")
            protocol["runway_turn"] = turn
            if sparse_turn:
                navigator_class = SparseRunwayTurnNavigator
            else:
                navigator_class = LimitedRunwayTurnNavigator if "split_depth" in turn else RunwayTurnNavigator
            options.update(turn=turn, deny_turn=task.get("deny_turn", False))
            continuous_settings = {**continuous_settings, "maximum_lookahead_m": turn["maximum_lookahead_m"]}
        self.navigator = navigator_class(
            old.protocol, case["start_m"], case["goal_m"], old.source, old.plan.limits,
            rolling=tier["rolling"], curve_settings=tier["rolling"], settings=continuous_settings,
            stop_s=protocol["mission"]["stop_duration_s"], role="nominal", front=self.front,
            sight=sight["sight"], calibration_settings=self.front_camera.config, **options,
        )
        self.navigator.map = ScreenedObservedMap(old.protocol)
        protocol.update(
            forward_experiment={"protocol_id": sight["protocol_id"], "role": "sight_nominal",
                                "transport_delay_s": self.delay_s, "settings": self.front,
                                "sensor_source": SOURCE},
            braking_sight=sight["sight"], depth_execution="RANGE_AND_FORWARD_HALFSPACE_SCREEN_V1",
            clearance_audit_execution=CLEARANCE_MODEL, plant_execution="SHARED_RK_STAGE_V3",
            reference_execution="PREPARED_CURVE_DERIVATIVES_V1",
            map_execution="SCREENED_OBSERVATION_QUERIES_V2",
        )
        self._scene(force=True)

    def reference(self, initial_position, base):
        limits = self.protocol.get("vertical_reference_limits")
        if limits is None:
            return super().reference(initial_position, base)
        ground = base["ground"]
        ground_target = ground["height_m"] + ground["leg_height_m"] - .02
        self.coordinator = VerticalLimitedCurveCoordinator(
            self.navigator, self.protocol["mission"], initial_position, ground_target, limits,
        )
        return self.coordinator.reference

    def transform_depth(self, step, packet):
        if self.fault_trigger_speed is None:
            return CurveMission.transform_depth(self, step, packet)
        accepted = self.coordinator.last_accepted
        current, _ = self.navigator.plan.at(step.time_s)
        if (not isinstance(current, CurveSegment) or accepted is None
                or accepted["source"] != "ESTIMATED"
                or not 0 < step.time_s - accepted["timestamp_s"] <= .01 + 1e-10):
            return packet
        speed = hypot(*accepted["velocity_enu_mps"])
        if speed < self.fault_trigger_speed:
            return packet
        self._injected(step, "STALE_DEPTH_DURING_SPEED_QUALIFIED_CURVE", {
            "estimate_time_s": accepted["timestamp_s"], "estimate_speed_mps": speed,
            "certificate_sha256": self.navigator.active_curve_proof["certificate_sha256"],
        })
        return replace(packet, timestamp_s=packet.timestamp_s - .15)

    def transform_reference(self, step, reference):
        reference = super().transform_reference(step, reference)
        settings = self.horizontal_feedforward
        if settings is None:
            return reference
        segment, _ = self.coordinator.reference.at(step.time_s)
        if segment.phase != "NAVIGATE":
            return reference
        # Compensate measured horizontal lag using the committed reference only.
        # Clamp lookahead at the segment end and leave the certified PVA untouched.
        t = step.time_s + settings["transport_preview_s"]
        span = settings["difference_interval_s"]
        acceleration = segment.evaluate(min(t, segment.end_s)).acceleration_ref_world_mps2[:2]
        following = segment.evaluate(min(t + span, segment.end_s)).acceleration_ref_world_mps2[:2]
        horizontal = acceleration + settings["lag_compensation_s"] * (following - acceleration) / span
        norm = hypot(*horizontal)
        cap = settings["maximum_feedforward_mps2"]
        if norm > cap:
            horizontal *= cap / norm
        return replace(reference, acceleration_ref_world_mps2=np.r_[
            horizontal, reference.acceleration_ref_world_mps2[2],
        ])

    def finish(self):
        try:
            super().finish()
        except NavigationRejected as error:
            task = self.protocol["curve_speed_experiment"]
            if (task["layout"] != "open" or self.case["obstacles"]
                    or str(error) != "NO_OBSTACLE_DISCOVERED"):
                raise
