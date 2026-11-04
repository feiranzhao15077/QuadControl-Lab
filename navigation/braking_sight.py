"""Brake-distance visibility before optional active-curve replacement."""

from dataclasses import replace

import numpy as np

from navigation.continuous_curve import ContinuousCurveNavigator
from navigation.forward_curve import ForwardCamera, ForwardCurveMission, ForwardCurveNavigator
from navigation.free_volume import balls_in_view
from navigation.screened_depth import ScreenedDepth


class LimitedFrontCamera(ForwardCamera):
    def __init__(self, *args, free_radius_cap_m, **kwargs):
        super().__init__(*args, **kwargs)
        self.free_radius_cap_m = free_radius_cap_m

    def sample(self, step, committed):
        packet = super().sample(step, committed)
        if self.free_radius_cap_m is None:
            return packet
        return replace(packet, free_radius_m=np.minimum(packet.free_radius_m, self.free_radius_cap_m))


class BrakingSightNavigator(ForwardCurveNavigator):
    def __init__(self, *args, sight, **kwargs):
        super().__init__(*args, **kwargs)
        self.sight = sight

    def _extend_curve(self, step, state, previous, reference, prior, started):
        if not self._front_allows(step, reference, prior):
            return "FRONT_DEPTH_KEEP_PRIOR_CERTIFIED_CURVE"
        # This navigator owns its settings and runs synchronously at a single
        # control boundary. Other planning and the retained stop use the old policy.
        planner = self.protocol["planner"]
        self.protocol["planner"] = {**planner, "timeout_s": self.sight["active_planning_budget_s"]}
        try:
            return ContinuousCurveNavigator._extend_curve(
                self, step, state, previous, reference, prior, started,
            )
        finally:
            self.protocol["planner"] = planner

    def _front_allows(self, step, reference, prior):
        frame = self.latest_front
        velocity = reference.velocity_ref_world_mps
        speed = float(np.linalg.norm(velocity))
        age = step.time_s - frame[0].timestamp_s if frame else None
        reaction_s = (max(0., age) + self.sight["control_period_s"]
                      + self.sight["active_planning_budget_s"]) if age is not None else None
        brake_m = prior["brake_family_bounds"]["speed_mps"] * prior["stop_duration_s"]
        reaction_m = prior["motion_bounds"]["speed_mps"] * reaction_s if reaction_s is not None else None
        required_m = reaction_m + brake_m + self.sight["forward_reserve_m"] if reaction_m is not None else None
        center = reference.position_ref_world_m
        radius = self.front["probe_radius_m"] + self.map.margin
        outcome = "MISSING"
        if frame:
            packet, origin, rotation = frame
            outcome = "STALE"
            if 0 <= age <= self.front["maximum_age_s"] + 1e-10:
                outcome = "UNOBSERVED_PROBE"
                if speed >= self.continuous["minimum_reference_speed_mps"]:
                    center = center + required_m * velocity / speed
                    available = step.time_s + reaction_s < prior["start_s"] + prior["duration_s"]
                    visible = available and balls_in_view(
                        ((center - origin) @ rotation)[None, :], np.array([radius]),
                        packet.free_radius_m, *self.camera_bounds,
                    )[0]
                    if visible:
                        outcome = "MEASURED_FORWARD_PROBE"
        self.event({
            "kind": "front_depth_gate", "time_s": step.time_s, "source": self.source,
            "prior_certificate_sha256": prior["certificate_sha256"],
            "frame_sequence": frame[0].sequence if frame else None, "capture_age_s": age,
            "reaction_s": reaction_s, "reaction_bound_m": reaction_m, "brake_bound_m": brake_m,
            "required_forward_m": required_m, "probe_center_enu_m": center.tolist(),
            "probe_radius_with_pose_margin_m": radius, "outcome": outcome,
        })
        return outcome == "MEASURED_FORWARD_PROBE"


class BrakingSightMission(ForwardCurveMission):
    navigator_class = BrakingSightNavigator

    def __init__(self, curve_spec, spec, role):
        super().__init__(curve_spec, spec, role)
        extension = self.protocol["mission"]["support_plane_extension_min_m"]
        settings = self.protocol["sensor"]
        cap = spec["roles"][role]["free_radius_cap_m"]
        self.front_camera = LimitedFrontCamera(self.world, settings, extension, self.front,
                                               free_radius_cap_m=cap)
        self.depth_sensor = ScreenedDepth(self.world, settings, extension)
        self.front_camera.sensor = ScreenedDepth(self.world, self.front_camera.config, extension)
        self.protocol["braking_sight"] = spec["sight"]
        self.protocol["depth_execution"] = "RANGE_AND_FORWARD_HALFSPACE_SCREEN_V1"
        self.protocol["plant_execution"] = "COMPACT_STAGE_STATE_V2"
        old = self.navigator
        self.navigator = self.navigator_class(
            old.protocol, self.case["start_m"], self.case["goal_m"], old.source, old.plan.limits,
            rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
            stop_s=old.stop_s, role="nominal", front=self.front, sight=spec["sight"],
            calibration_settings=self.front_camera.config,
        )
        self._scene(force=True)
