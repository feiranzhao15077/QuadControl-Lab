"""Opt-in collinear replanning from the current reference, using observed space only."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from controllers.reference import PositionReference
from navigation.online import ObservedNavigator
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment

MODEL = "OBSERVED_COLLINEAR_C2_ROLLING_V1"


def hull_bounds(points, depth=5):
    """Conservative Bernstein hull bounds after dyadic de Casteljau subdivision."""
    batches = np.asarray(points, dtype=float)[None, :]
    for _ in range(depth):
        work = batches
        left, right = [work[:, 0]], [work[:, -1]]
        for _ in range(work.shape[1] - 1):
            work = (work[:, :-1] + work[:, 1:]) / 2
            left.append(work[:, 0])
            right.append(work[:, -1])
        batches = np.concatenate((np.stack(left, axis=1), np.stack(right[::-1], axis=1)))
    return float(batches.min()), float(batches.max())


@dataclass
class RollingSegment:
    start_s: float
    duration_s: float
    start_m: np.ndarray
    end_m: np.ndarray
    direction: np.ndarray
    coefficients: np.ndarray
    control_distances: np.ndarray
    phase: str = "NAVIGATE"

    @property
    def end_s(self):
        return self.start_s + self.duration_s

    def scalar(self, t, order):
        u = float(np.clip((t - self.start_s) / self.duration_s, 0, 1))
        c = self.coefficients
        # Degree <= 5: analytic polynomial derivatives, no sampled finite differences.
        return sum(c[k] * math.factorial(k) / math.factorial(k - order) * u ** (k - order)
                   for k in range(order, 6)) / self.duration_s**order

    def evaluate(self, t):
        return PositionReference(
            position_ref_world_m=self.start_m + self.scalar(t, 0) * self.direction,
            velocity_ref_world_mps=self.scalar(t, 1) * self.direction,
            acceleration_ref_world_mps2=self.scalar(t, 2) * self.direction,
            yaw_ref_rad=0.0,
        )

    def jerk(self, t):
        return abs(self.scalar(t, 3))

    def bounds(self):
        points = self.control_distances
        result = {"position_m": hull_bounds(points)}
        for degree, name in zip((5, 4, 3), ("speed_mps", "acceleration_mps2", "jerk_mps3"),
                                strict=True):
            points = degree * np.diff(points) / self.duration_s
            result[name] = hull_bounds(points)
        return result


def splice(reference, t, target, limits):
    """Find a bounded monotone straight quintic matching current p/v/a and ending at rest."""
    start = reference.position_ref_world_m.copy()
    delta = np.asarray(target, dtype=float) - start
    distance = float(np.linalg.norm(delta))
    if distance < 1e-9:
        return None
    direction = delta / distance
    v = float(reference.velocity_ref_world_mps @ direction)
    a = float(reference.acceleration_ref_world_mps2 @ direction)
    if v <= 0 or np.linalg.norm(reference.velocity_ref_world_mps - v * direction) > 1e-10:
        return None
    if np.linalg.norm(reference.acceleration_ref_world_mps2 - a * direction) > 1e-10:
        return None
    minimum = max(1.0, distance / limits["speed_mps"])
    first = math.ceil(minimum / .25)
    for tick in range(first, first + 160):
        duration = tick * .25
        vt, at = v * duration, a * duration**2
        controls = np.array([0., vt / 5, 2 * vt / 5 + at / 20,
                             distance, distance, distance])
        # The entire convex hull stays on the certified line, including its endpoints.
        if controls.min() < 0 or controls.max() > distance:
            continue
        c = np.array([0., vt, at / 2, 10 * distance - 6 * vt - 1.5 * at,
                      -15 * distance + 8 * vt + 1.5 * at,
                      6 * distance - 3 * vt - .5 * at])
        segment = RollingSegment(t, duration, start, np.array(target), direction, c, controls)
        bounds = segment.bounds()
        if bounds["speed_mps"][0] < -1e-12:
            continue
        if all(max(abs(x) for x in bounds[key]) <= limits[key] for key in (
            "speed_mps", "acceleration_mps2", "jerk_mps3"
        )):
            return segment
    return None


class RollingNavigator(ObservedNavigator):
    def __init__(self, *args, rolling, **kwargs):
        super().__init__(*args, **kwargs)
        self.rolling = rolling
        self.attempted_segment = None
        self.rolling_attempts = self.rolling_commits = 0

    def control(self, step, state, source):
        segment, reference = self.plan.at(step.time_s)
        if segment.phase != "NAVIGATE":
            return super().control(step, state, source)
        self.ingest(step, state, source)  # Existing timestamp/source checks remain mandatory.
        fraction = (step.time_s - segment.start_s) / segment.duration_s
        if (fraction < self.rolling["splice_fraction"] or self.attempted_segment is segment
                or np.linalg.norm(segment.end_m - self.plan.goal) < 1e-10):
            return
        self.attempted_segment = segment
        self.rolling_attempts += 1
        started = time.perf_counter()
        reason = self._try_roll(step, state, segment, reference, started)
        self.event({"kind": "rolling_attempt", "time_s": step.time_s,
                    "accepted": reason == "ACCEPTED", "reason": reason,
                    "wall_s": time.perf_counter() - started, "source": source})

    def _try_roll(self, step, state, previous, reference, started):
        if np.linalg.norm(state.position_world_m - reference.position_ref_world_m) > \
                self.settings["settled_error_m"]:
            return "TRACKING_NOT_READY"
        timeout = self.protocol["planner"]["timeout_s"]
        if timeout <= 0:
            return "TIMEOUT_KEEP_PRIOR_CERTIFIED_STOP"
        try:
            path = plan_path(self.map, previous.end_m, self.plan.goal,
                             self.protocol["planner"])["lattice_path_enu_m"]
        except PlanningRejected as error:
            return error.reason + "_KEEP_PRIOR_CERTIFIED_STOP"
        delta = previous.end_m - previous.start_m
        direction = delta / np.linalg.norm(delta)
        candidates = []
        for point in path[1:]:
            extension = np.array(point) - previous.end_m
            along = float(extension @ direction)
            if (along <= 1e-10 or along > self.settings["horizon_m"] + 1e-10
                    or np.linalg.norm(extension - along * direction) > 1e-10):
                break  # A corner/reversal keeps its old stop; never shortcut across it.
            candidates.append(np.array(point))
        for target in reversed(candidates):
            if time.perf_counter() - started >= timeout:
                return "TIMEOUT_KEEP_PRIOR_CERTIFIED_STOP"
            if self.visits.get(tuple(target), 0) and not np.allclose(target, self.plan.goal):
                continue
            new = splice(reference, step.time_s, target, self.plan.limits)
            if new is None:
                continue
            accepted, nodes = self.map.certify(
                new.start_m, target, self.settings["certificate_subdivision_depth"]
            )
            self.certificate_nodes += nodes
            if not accepted or time.perf_counter() - started >= timeout:
                continue
            added = float(np.linalg.norm(target - previous.end_m))
            if self.executed_reference_length + added > self.settings["maximum_executed_path_m"]:
                return "PATH_BUDGET_KEEP_PRIOR_CERTIFIED_STOP"
            self.executed_reference_length += added
            self.plans += 1
            self.replans += 1
            self.rolling_commits += 1
            if self.map.revision > self.map_revision_at_plan and path != self.remaining_route:
                self.observation_path_changes += 1
            self.map_revision_at_plan = self.map.revision
            self.remaining_route = path[path.index(tuple(target)):]
            self.plan.current = new
            self.plan.hold = Segment(new.end_s, self.plan.time, target.copy(), target.copy(),
                                     "HOVER")
            self.plan.segments.extend([new, self.plan.hold])
            if np.linalg.norm(target - self.plan.goal) < 1e-10:
                self.plan.arrivals[0] = (new.end_s + self.settings["minimum_hold_s"], target.copy())
            self.map.spheres.append((target.copy(), self.map.radius))
            self.committed_points.append(target.tolist())
            self.visits[tuple(target)] = self.visits.get(tuple(target), 0) + 1
            self.scene_revision += 1
            self.settled, self.status = 0.0, "NAVIGATE"
            wall = time.perf_counter() - started
            self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, wall)
            self.event({
                "kind": "rolling_plan_committed", "model": MODEL, "time_s": step.time_s,
                "source": self.source, "map_revision": self.map.revision,
                "frame_sequences": [v.packet.sequence for v in self.map.evidence_views],
                "start_enu_m": new.start_m.tolist(), "target_enu_m": target.tolist(),
                "bypassed_stop_enu_m": previous.end_m.tolist(), "duration_s": new.duration_s,
                "initial_velocity_enu_mps": reference.velocity_ref_world_mps.tolist(),
                "initial_acceleration_enu_mps2": reference.acceleration_ref_world_mps2.tolist(),
                "coefficients": new.coefficients.tolist(),
                "bernstein_control_distances_m": new.control_distances.tolist(),
                "conservative_bounds": new.bounds(), "planning_wall_s": wall,
                "added_reference_length_m": added,
                "accepted_position_enu_m": state.position_world_m.tolist(),
            })
            return "ACCEPTED"
        return "NO_CERTIFIED_COLLINEAR_EXTENSION_KEEP_PRIOR_STOP"

    def report(self):
        return {**super().report(), "rolling": {
            "model": MODEL, "attempts": self.rolling_attempts, "commits": self.rolling_commits,
            "scope": "COLLINEAR_ONLY_CORNERS_AND_UNCERTIFIED_EXTENSIONS_KEEP_PRIOR_STOP",
        }}
