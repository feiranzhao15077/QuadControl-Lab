"""Speed-loss handoff scheduling on certified references, never physical truth."""

import numpy as np

from navigation.async_curve import AsyncCurveNavigator
from navigation.async_curve_mission import AsyncCurveMission
from navigation.curve_certificate import CurveSegment
from navigation.free_volume import balls_in_view

MODEL = "CERTIFIED_REFERENCE_SPEED_LOSS_SCHEDULE_V1"


def validate_schedule(schedule):
    if (
        not np.isfinite(schedule["retained_peak_speed_fraction"])
        or not 0.0 < schedule["retained_peak_speed_fraction"] < 1.0
        or not np.isfinite(schedule["minimum_ownership_s"])
        or schedule["minimum_ownership_s"] < 0.01
    ):
        raise ValueError("Invalid reference-speed schedule")
    horizon = schedule.get("visibility_guard_horizon_s")
    if horizon is not None and (not np.isfinite(horizon) or horizon < 0.01):
        raise ValueError("Invalid visibility guard horizon")
    if schedule.get("speed_peak_scope", "SEGMENT") not in {"SEGMENT", "CHAIN"}:
        raise ValueError("Invalid speed peak scope")


class CruiseScheduleNavigator(AsyncCurveNavigator):
    def __init__(self, *args, schedule, **kwargs):
        validate_schedule(schedule)
        super().__init__(*args, **kwargs)
        self.schedule = dict(schedule)
        self.schedule_segment = None
        self.future_peak_speed = 0.0

    def ready(self, step, segment):
        age = step.time_s - segment.start_s
        future_s = step.time_s + self.async_settings["lead_physics_steps"] * step.dt_physics_s
        speed = float(np.linalg.norm(segment.evaluate(future_s).velocity_ref_world_mps))
        if self.schedule_segment is not segment:
            self.schedule_segment = segment
            if self.schedule.get("speed_peak_scope", "SEGMENT") == "SEGMENT":
                self.future_peak_speed = speed
        self.future_peak_speed = max(self.future_peak_speed, speed)
        if not self.active_splices:
            eligible = age / segment.duration_s >= self.rolling["splice_fraction"]
            reason = "INITIAL_LAUNCH_FRACTION"
        else:
            eligible = (
                age >= self.schedule["minimum_ownership_s"]
                and self.future_peak_speed > 0.0
                and speed <= self.schedule["retained_peak_speed_fraction"] * self.future_peak_speed
            )
            reason = "PREDICTED_REFERENCE_SPEED_LOSS"
        decision = {
            "reason": reason,
            "age_s": age,
            "future_time_s": future_s,
            "future_reference_speed_mps": speed,
            "future_peak_reference_speed_mps": self.future_peak_speed,
        }
        if (
            self.active_splices
            and age >= self.schedule["minimum_ownership_s"]
            and self.schedule.get("visibility_guard_horizon_s") is not None
        ):
            guard = self.forward_reserve(step, segment)
            decision["forward_reserve"] = guard
            if not eligible and guard["outcome"] == "PREDICTED_FORWARD_RESERVE_LOSS":
                eligible = True
                decision["reason"] = "PREDICTED_FORWARD_RESERVE_LOSS"
        return eligible, decision

    def forward_reserve(self, step, segment):
        frame = self.latest_front
        future_s = step.time_s + self.schedule["visibility_guard_horizon_s"]
        result = {
            "time_s": future_s,
            "outcome": "MEASUREMENT_UNAVAILABLE",
            "frame_sequence": frame[0].sequence if frame else None,
        }
        if frame is None:
            return result
        packet, origin, rotation = frame
        age = step.time_s - packet.timestamp_s
        result["capture_age_s"] = age
        if not 0.0 <= age <= self.front["maximum_age_s"] + 1e-10:
            return result
        prior = self.active_curve_proof
        reaction = age + self.sight["control_period_s"] + self.sight["active_planning_budget_s"]
        distance = (
            prior["motion_bounds"]["speed_mps"] * reaction
            + prior["brake_family_bounds"]["speed_mps"] * prior["stop_duration_s"]
            + self.sight["forward_reserve_m"]
        )
        reference = segment.evaluate(future_s)
        velocity = reference.velocity_ref_world_mps
        speed = float(np.linalg.norm(velocity))
        center = reference.position_ref_world_m
        if speed > 0.0:
            center = center + distance * velocity / speed
        radius = self.front["probe_radius_m"] + self.map.margin
        visible = (
            speed >= self.continuous["minimum_reference_speed_mps"]
            and future_s + reaction < segment.end_s
            and balls_in_view(
                ((center - origin) @ rotation)[None],
                np.array([radius]),
                packet.free_radius_m,
                *self.camera_bounds,
            )[0]
        )
        result.update(
            outcome="MEASURED_FORWARD_RESERVE" if visible else "PREDICTED_FORWARD_RESERVE_LOSS",
            reaction_s=reaction,
            required_forward_m=distance,
            probe_center_enu_m=center.tolist(),
            probe_radius_m=radius,
        )
        return result

    def control(self, step, state, source):
        segment, reference = self.plan.at(step.time_s)
        if segment.phase != "NAVIGATE" or self.transaction is not None:
            return super().control(step, state, source)
        self.ingest(step, state, source)
        self.async_control_boundaries += 1
        if (
            self.async_role == "disabled"
            or not isinstance(segment, CurveSegment)
            or self.active_splices >= len(self.async_settings["targets_enu_m"])
            or self.attempted_segment is segment
        ):
            return
        eligible, decision = self.ready(step, segment)
        if not eligible:
            return
        self.attempted_segment = segment
        self.rolling_attempts += 1
        self.event(
            {
                "kind": "cruise_schedule_trigger",
                "time_s": step.time_s,
                "source": "ESTIMATED_FORWARD_DEPTH_AND_CERTIFIED_REFERENCE"
                if decision["reason"] == "PREDICTED_FORWARD_RESERVE_LOSS"
                else "CERTIFIED_REFERENCE_ONLY",
                "active_splices_before": self.active_splices,
                "prior_certificate_sha256": self.active_curve_proof["certificate_sha256"],
                **decision,
            }
        )
        self._submit(step, state, segment, reference)


class CruiseScheduleMission(AsyncCurveMission):
    def __init__(self, *args, schedule, **kwargs):
        validate_schedule(schedule)
        super().__init__(*args, **kwargs)
        old = self.navigator
        self.navigator = CruiseScheduleNavigator(
            old.protocol,
            self.case["start_m"],
            self.case["goal_m"],
            old.source,
            old.plan.limits,
            rolling=old.rolling,
            curve_settings=old.curve_settings,
            settings=old.continuous,
            stop_s=old.stop_s,
            front=old.front,
            sight=old.sight,
            calibration_settings=self.front_camera.config,
            runway=old.runway,
            turn=old.turn,
            async_settings=old.async_settings,
            role=old.async_role,
            broker=old.broker,
            schedule=schedule,
        )
        self.navigator.map = old.map
        self.protocol["cruise_schedule"] = {"model": MODEL, "settings": schedule}
        self._scene(force=True)
