"""Authoritative ENU closed boxes and conservative continuous swept-sphere audit."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from itertools import pairwise

import numpy as np


def vector3(value):
    result = tuple(float(x) for x in value)
    if len(result) != 3 or not all(math.isfinite(x) for x in result):
        raise ValueError("World coordinates must be three finite SI values")
    return result


@dataclass(frozen=True)
class Box:
    id: str
    low: tuple[float, float, float]
    high: tuple[float, float, float]

    @classmethod
    def parse(cls, data):
        box = cls(data["id"], vector3(data["min_enu_m"]), vector3(data["max_enu_m"]))
        if not box.id or any(a >= b for a, b in zip(box.low, box.high, strict=True)):
            raise ValueError("World box must have positive volume and an identity")
        return box

    def document(self):
        return {"id": self.id, "min_enu_m": self.low, "max_enu_m": self.high}


def intersects(start, end, box: Box, margin=0.0):
    """Inclusive exact line/expanded-AABB slab test, including parallel axes."""
    enter, leave = 0.0, 1.0
    for a in range(3):
        delta = end[a] - start[a]
        low, high = box.low[a] - margin, box.high[a] + margin
        if abs(delta) < 1e-15:
            if start[a] < low or start[a] > high:
                return False
        else:
            near, far = sorted(((low - start[a]) / delta, (high - start[a]) / delta))
            enter, leave = max(enter, near), min(leave, far)
            if enter > leave:
                return False
    return True


def segment_box_distance(start, end, box: Box):
    """Exact Euclidean minimum: squared point/box distance is piecewise quadratic."""
    delta = [end[a] - start[a] for a in range(3)]
    breaks = {0.0, 1.0}
    for a in range(3):
        if delta[a] != 0:
            for bound in (box.low[a], box.high[a]):
                t = (bound - start[a]) / delta[a]
                if 0 < t < 1:
                    breaks.add(t)
    best = math.inf
    for left, right in pairwise(sorted(breaks)):
        midpoint = (left + right) / 2
        aa = bb = 0.0
        for a in range(3):
            value = start[a] + midpoint * delta[a]
            bound = box.low[a] if value < box.low[a] else box.high[a]
            if value < box.low[a] or value > box.high[a]:
                aa += delta[a] ** 2
                bb += delta[a] * (start[a] - bound)
        t = min(right, max(left, -bb / aa)) if aa else midpoint
        squared = sum(
            max(box.low[a] - start[a] - t * delta[a], start[a] + t * delta[a] - box.high[a], 0.0)
            ** 2
            for a in range(3)
        )
        best = min(best, squared)
    return math.sqrt(best)


class World:
    def __init__(self, case, protocol):
        self.id = case["id"]
        self.low = vector3(protocol["world_min_enu_m"])
        self.high = vector3(protocol["world_max_enu_m"])
        self.boxes = tuple(Box.parse(row) for row in case["obstacles"])
        if len({box.id for box in self.boxes}) != len(self.boxes):
            raise ValueError("Duplicate obstacle identity")
        self.radius = protocol["body_envelope_radius_m"]
        self.clearance = protocol["minimum_surface_clearance_m"]
        self.inflation = sum(
            protocol[key]
            for key in (
                "body_envelope_radius_m",
                "minimum_surface_clearance_m",
                "tracking_budget_m",
                "braking_reserve_m",
            )
        )

    def flight_inside(self, point):
        return all(
            self.low[a] + self.inflation <= point[a] <= self.high[a] - self.inflation
            for a in range(3)
        )

    def line_free(self, start, end, *, ground_leg=False):
        if not ground_leg and not (self.flight_inside(start) and self.flight_inside(end)):
            return False
        if ground_leg and not all(
            self.low[a] + self.inflation <= p[a] <= self.high[a] - self.inflation
            for p in (start, end)
            for a in (0, 1)
        ):
            return False
        return not any(intersects(start, end, box, self.inflation) for box in self.boxes)

    def payload(self, points):
        data = {
            "schema": "quadcontrol.world.v1",
            "world_id": self.id,
            "bounds_min_enu_m": self.low,
            "bounds_max_enu_m": self.high,
            "body_radius_m": self.radius,
            "inflation_m": self.inflation,
            "minimum_clearance_m": self.clearance,
            "obstacles": [box.document() for box in self.boxes],
            "planned_path": [{"position_enu_m": list(point)} for point in points],
            "map_source": "COMPLETE_KNOWN_AUTHORITATIVE_MAP",
        }
        raw = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
        return raw, hashlib.sha256(raw.encode()).hexdigest()


class ContinuousAudit:
    """Bounds every RK4 dense cubic, independent of planner and observation source."""

    def __init__(self, world, braking=None):
        self.world, self.braking = world, braking
        self.stages = []
        self.minimum = math.inf
        self.maximum_curve_bound = 0.0
        self.intervals = self.violations = self.collisions = 0
        self.brake_origin = None
        self.brake_distance = self.stop_dwell = 0.0
        self.stopped_at = None

    def dynamics(self, delegate):
        def evaluate(step, vector, plant_input):
            derivative = delegate(step, vector, plant_input)
            if not self.stages:
                self.start = np.array(vector[:3], copy=True)
            self.stages.append(np.array(derivative[:3], copy=True))
            return derivative

        return evaluate

    def committed(self, step, vector, dt):
        if len(self.stages) != 4:
            raise RuntimeError("Continuous audit requires the four unchanged RK4 stages")
        start, end = self.start, vector[:3]
        chord = end - start
        # RK4 cubic Hermite continuous extension in Bezier form. Convexity bounds
        # the entire curve's distance from its chord by its control-point deltas.
        bound = max(
            float(np.linalg.norm((dt * self.stages[0] - chord) / 3)),
            float(np.linalg.norm((chord - dt * self.stages[3]) / 3)),
        )
        self.stages.clear()
        obstacle_distance = min(
            (segment_box_distance(start, end, box) for box in self.world.boxes),
            default=math.inf,
        )
        boundary_distance = min(
            *(min(start[a], end[a]) - self.world.low[a] for a in (0, 1)),
            *(self.world.high[a] - max(start[a], end[a]) for a in range(3)),
        )
        clearance = min(obstacle_distance, boundary_distance) - self.world.radius - bound
        self.minimum = min(self.minimum, clearance)
        self.maximum_curve_bound = max(self.maximum_curve_bound, bound)
        self.intervals += 1
        self.collisions += int(clearance <= 0)
        self.violations += int(clearance < self.world.clearance - 1e-12)
        if self.braking:
            brake_s = self.braking["brake_start_s"]
            if step * dt >= brake_s - 1e-10:
                if self.brake_origin is None:
                    self.brake_origin = start.copy()
                self.brake_distance = max(
                    self.brake_distance, float(np.linalg.norm(end - self.brake_origin)) + bound
                )
                speed = float(np.linalg.norm(vector[3:6]))
                self.stop_dwell = (
                    self.stop_dwell + dt if speed <= self.braking["stop_speed_mps"] else 0
                )
                if self.stopped_at is None and self.stop_dwell >= self.braking["stop_dwell_s"]:
                    self.stopped_at = (step + 1) * dt
        if self.violations:
            raise RuntimeError(f"Continuous clearance violation: {clearance} m at step {step}")
        return clearance, bound

    def report(self):
        data = {
            "interval_count": self.intervals,
            "minimum_surface_clearance_lower_bound_m": self.minimum,
            "maximum_dense_curve_chord_deviation_bound_m": self.maximum_curve_bound,
            "collision_count": self.collisions,
            "clearance_violations": self.violations,
        }
        if self.braking:
            data.update(
                braking_displacement_m=self.brake_distance,
                stop_dwell_completed_at_s=self.stopped_at,
            )
        return data

    def finish(self):
        if not self.intervals or self.violations:
            raise RuntimeError("Continuous clearance certificate is incomplete or failed")
        if self.braking and (
            self.brake_distance > self.braking["maximum_distance_m"]
            or self.stopped_at is None
            or self.stopped_at - self.braking["brake_start_s"]
            > self.braking["stop_deadline_from_brake_s"]
        ):
            raise RuntimeError("Frozen controlled-braking reserve was not met")
