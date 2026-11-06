"""Speed-loss handoff scheduling on certified references, never physical truth."""

import numpy as np

from navigation.async_curve import AsyncCurveNavigator
from navigation.async_curve_mission import AsyncCurveMission
from navigation.curve_certificate import CurveSegment

MODEL = "CERTIFIED_REFERENCE_SPEED_LOSS_SCHEDULE_V1"


def validate_schedule(schedule):
    if (
        not np.isfinite(schedule["retained_peak_speed_fraction"])
        or not 0.0 < schedule["retained_peak_speed_fraction"] < 1.0
        or not np.isfinite(schedule["minimum_ownership_s"])
        or schedule["minimum_ownership_s"] < 0.01
    ):
        raise ValueError("Invalid reference-speed schedule")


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
        return eligible, {
            "reason": reason,
            "age_s": age,
            "future_time_s": future_s,
            "future_reference_speed_mps": speed,
            "future_peak_reference_speed_mps": self.future_peak_speed,
        }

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
                "source": "CERTIFIED_REFERENCE_ONLY",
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
