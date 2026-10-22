"""Rest-to-rest quintic position/velocity/acceleration references, never vehicle state."""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil, sqrt

import numpy as np

from controllers.reference import PositionReference


@dataclass(frozen=True)
class Segment:
    start_s: float
    duration_s: float
    start_m: np.ndarray
    end_m: np.ndarray
    phase: str

    @property
    def end_s(self) -> float:
        return self.start_s + self.duration_s

    def evaluate(self, time_s: float) -> PositionReference:
        u = float(np.clip((time_s - self.start_s) / self.duration_s, 0, 1))
        delta = self.end_m - self.start_m
        s = u**3 * (10 + u * (-15 + 6 * u))
        ds = 30 * u**2 * (1 - u) ** 2 / self.duration_s
        dds = 60 * u * (1 - 3 * u + 2 * u**2) / self.duration_s**2
        return PositionReference(
            position_ref_world_m=self.start_m + s * delta,
            yaw_ref_rad=0.0,
            velocity_ref_world_mps=ds * delta,
            acceleration_ref_world_mps2=dds * delta,
        )

    def jerk(self, time_s: float) -> float:
        u = float(np.clip((time_s - self.start_s) / self.duration_s, 0, 1))
        return float(
            np.linalg.norm(
                (self.end_m - self.start_m) * (60 - 360 * u + 360 * u * u) / self.duration_s**3
            )
        )


class ReferencePlan:
    def __init__(self, scenario: dict, protocol: dict, initial_position: np.ndarray):
        self.segments: list[Segment] = []
        self.arrivals: list[tuple[float, np.ndarray]] = []
        self.position = np.array(initial_position, dtype=float, copy=True)
        self.time = 0.0
        self.protocol = protocol
        if scenario.get("hover_only"):
            target = np.array(scenario["waypoints_m"][0], dtype=float)
            self.position = target
            self.add(target, scenario["hold_s"], "HOVER")
            self.arrivals.append((self.time, target.copy()))
            return
        self.add(
            self.position,
            1.0 if scenario["start_on_ground"] else 2.0,
            "READY" if scenario["start_on_ground"] else "HOVER",
        )
        for index, values in enumerate(scenario["waypoints_m"]):
            target = np.array(values, dtype=float)
            phase = "TAKEOFF" if index == 0 and scenario["start_on_ground"] else "NAVIGATE"
            self.add(target, self.travel_time(target), phase)
            self.add(target, scenario["hold_s"], "HOVER")
            self.arrivals.append((self.time, target.copy()))
        if scenario["land"]:
            target = self.position.copy()
            # A reference slightly below the unloaded feet makes contact observable.
            # The state is never clipped, reset or teleported to this reference.
            target[2] = protocol["ground"]["height_m"] + protocol["ground"]["leg_height_m"] - 0.02
            self.add(target, self.travel_time(target), "LAND")
            self.add(target, 5.0, "LAND")

    def travel_time(self, target: np.ndarray) -> float:
        distance = float(np.linalg.norm(target - self.position))
        limits = self.protocol["reference_limits"]
        duration = max(
            1.0,
            1.875 * distance / limits["speed_mps"],
            sqrt((10 / sqrt(3)) * distance / limits["acceleration_mps2"]),
            (60 * distance / limits["jerk_mps3"]) ** (1 / 3),
        )
        dt = self.protocol["dt_outer_s"]
        return ceil(duration / dt) * dt

    def add(self, target: np.ndarray, duration: float, phase: str) -> None:
        self.segments.append(
            Segment(self.time, duration, self.position.copy(), target.copy(), phase)
        )
        self.time += duration
        self.position = target.copy()

    def at(self, time_s: float) -> tuple[Segment, PositionReference]:
        for segment in self.segments:
            if time_s < segment.end_s - 1e-10:
                return segment, segment.evaluate(time_s)
        segment = self.segments[-1]
        return segment, segment.evaluate(time_s)
