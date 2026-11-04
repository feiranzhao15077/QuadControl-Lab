"""Independently timed body-forward depth as an additional active-curve gate."""

import json
from collections import deque
from dataclasses import replace

import numpy as np

from core.contracts.depth_measurement import calibration
from navigation.continuous_curve import ContinuousCurveMission, ContinuousCurveNavigator
from navigation.free_volume import balls_in_view
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.online import NavigationRejected

SOURCE = "SIMULATED_INDEPENDENT_BODY_FORWARD_DEPTH_V1"


class ForwardCamera:
    def __init__(self, world, base_sensor, extension, settings):
        self.config = {**base_sensor, **settings["camera"], "source": SOURCE,
                       "scan_roll_pattern_deg": [0.0]}
        self.config["range_m"] = float(self.config["range_m"])
        self.sensor = SupportPlaneFilteredDepth(world, self.config, extension)
        self.noise = np.random.default_rng(settings["noise_seed"])
        self.error_bound = settings["range_error_bound_m"]
        self.sequence = 0

    def sample(self, step, committed):
        # The frozen simulator selects its body +X view at scan ordinal zero.
        # A separate counter owns the independent stream's identity and cadence.
        self.sensor.count = 0
        ideal = self.sensor.sample(step, committed)
        self.last_ideal = ideal
        perturbation = self.noise.uniform(-self.error_bound, self.error_bound, len(ideal.ranges_m))
        ranges = np.clip(ideal.ranges_m + perturbation * ideal.hit_mask, 0., self.config["range_m"])
        free = np.maximum(0., np.minimum(ranges, ideal.free_radius_m) - self.error_bound)
        packet = replace(ideal, sequence=self.sequence, ranges_m=ranges, free_radius_m=free)
        self.sequence += 1
        return packet


class ForwardCurveNavigator(ContinuousCurveNavigator):
    def __init__(self, *args, front, calibration_settings, **kwargs):
        super().__init__(*args, **kwargs)
        self.front = front
        self.camera_bounds = calibration(calibration_settings)[:4]
        self.latest_front = None

    def _extend_curve(self, step, state, previous, reference, prior, started):
        if not self._front_allows(step, reference, prior):
            return "FRONT_DEPTH_KEEP_PRIOR_CERTIFIED_CURVE"
        return super()._extend_curve(step, state, previous, reference, prior, started)

    def _front_allows(self, step, reference, prior):
        frame = self.latest_front
        v = reference.velocity_ref_world_mps
        speed = float(np.linalg.norm(v))
        center = (reference.position_ref_world_m + self.front["lookahead_m"] * v / speed
                  if speed > 0 else reference.position_ref_world_m)
        radius = self.front["probe_radius_m"] + self.map.margin
        outcome = "MISSING"
        age = None
        if frame is not None:
            packet, origin, rotation = frame
            age = step.time_s - packet.timestamp_s
            outcome = "STALE"
            if 0 <= age <= self.front["maximum_age_s"] + 1e-10:
                clear = speed >= self.continuous["minimum_reference_speed_mps"] and balls_in_view(
                    ((center - origin) @ rotation)[None, :], np.array([radius]),
                    packet.free_radius_m, *self.camera_bounds,
                )[0]
                outcome = "MEASURED_FORWARD_PROBE" if clear else "UNOBSERVED_PROBE"
        self.event({
            "kind": "front_depth_gate", "time_s": step.time_s, "source": self.source,
            "prior_certificate_sha256": prior["certificate_sha256"],
            "frame_sequence": frame[0].sequence if frame is not None else None,
            "capture_age_s": age, "probe_center_enu_m": center.tolist(),
            "probe_radius_with_pose_margin_m": radius, "outcome": outcome,
        })
        return outcome == "MEASURED_FORWARD_PROBE"


class ForwardCurveMission(ContinuousCurveMission):
    def __init__(self, curve_spec, spec, role):
        super().__init__(curve_spec, "nominal")
        self.front = spec["front"]
        self.delay_s = spec["roles"][role]["transport_delay_s"]
        self.front_camera = ForwardCamera(
            self.world, self.protocol["sensor"],
            self.protocol["mission"]["support_plane_extension_min_m"], self.front,
        )
        if self.front_camera.config["range_m"] != self.protocol["sensor"]["range_m"]:
            raise ValueError("Forward and scanning pose margins require the same calibrated range")
        self.stride = round(self.front["period_s"] / .001)
        if abs(self.stride * .001 - self.front["period_s"]) > 1e-12:
            raise ValueError("Forward period must be aligned to the fixed plant step")
        self.protocol["forward_experiment"] = {
            "protocol_id": spec["protocol_id"], "role": role, "transport_delay_s": self.delay_s,
            "settings": self.front, "sensor_source": SOURCE,
        }
        old = self.navigator
        self.navigator = ForwardCurveNavigator(
            old.protocol, self.case["start_m"], self.case["goal_m"], old.source, old.plan.limits,
            rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
            stop_s=old.stop_s, role="nominal", front=self.front,
            calibration_settings=self.front_camera.config,
        )
        self.front_pending = None
        self.front_in_flight = deque()
        self._scene(force=True)

    def open(self, path, event):
        super().open(path, event)
        self.front_log = (path / "front-depth.jsonl").open("x", encoding="utf-8")
        self.streams.append(self.front_log)

    def sample_depth(self, step, committed):
        super().sample_depth(step, committed)
        if (self.mission_state == "NAVIGATE" and not self.coordinator.failure
                and step.step_index % self.stride == 0):
            if self.front_pending is not None:
                raise NavigationRejected("UNBOUND_FORWARD_CAPTURE")
            self.front_pending = self.front_camera.sample(step, committed)

    def control(self, step, state, source):
        packet = self.front_pending
        if packet is not None:
            if (source != "ESTIMATED" or packet.source != SOURCE
                    or packet.sample_index != step.step_index or packet.timestamp_s != step.time_s):
                raise NavigationRejected("FORWARD_CAPTURE_REQUIRES_SAME_BOUNDARY_ESTIMATE")
            self.front_pending = None
            release = packet.timestamp_s + self.delay_s
            self.front_log.write(json.dumps({
                "packet": packet.document(), "source": source, "pose_time_s": step.time_s,
                "position_enu_m": state.position_world_m.tolist(),
                "attitude_wxyz": state.attitude_wb.tolist(), "scheduled_release_s": release,
                "ideal_ranges_audit_only_m": self.front_camera.last_ideal.ranges_m.tolist(),
                "ideal_free_radius_audit_only_m": self.front_camera.last_ideal.free_radius_m.tolist(),
            }) + "\n")
            self.front_in_flight.append((release, packet, state))
        while self.front_in_flight and self.front_in_flight[0][0] <= step.time_s + 1e-10:
            release, packet, pose = self.front_in_flight.popleft()
            self.navigator.latest_front = (packet, pose.position_world_m, pose.rotation_wb)
            self.navigator.event({"kind": "front_depth_release", "time_s": step.time_s,
                                  "frame_sequence": packet.sequence, "capture_s": packet.timestamp_s,
                                  "scheduled_release_s": release, "source": source})
        super().control(step, state, source)
