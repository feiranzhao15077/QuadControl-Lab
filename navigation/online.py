"""Observation-only stopped local planner. It has no sensor or truth-world handle."""

import math
import time

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from navigation.observed_map import ObservedMap
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment


class NavigationRejected(RuntimeError):
    pass


class OnlineReference:
    def __init__(self, start, goal, settings, limits):
        self.time = settings["maximum_duration_s"]
        self.settings, self.limits = settings, limits
        self.current = Segment(0.0, self.time, np.array(start), np.array(start), "REPLAN")
        self.hold = self.current
        self.arrivals = [(math.inf, np.array(goal))]
        self.goal = np.array(goal)
        self.segments = [self.current]

    def at(self, t):
        segment = self.hold if t >= self.current.end_s - 1e-10 else self.current
        return segment, segment.evaluate(t)

    def commit(self, t, target):
        start = self.hold.end_m.copy()
        distance = float(np.linalg.norm(target - start))
        limits = self.limits
        duration = max(
            1.0,
            1.875 * distance / limits["speed_mps"],
            math.sqrt((10 / math.sqrt(3)) * distance / limits["acceleration_mps2"]),
            (60 * distance / limits["jerk_mps3"]) ** (1 / 3),
        )
        duration = math.ceil(duration / 0.05) * 0.05
        self.current = Segment(t, duration, start, np.array(target), "NAVIGATE")
        self.hold = Segment(
            self.current.end_s,
            self.time,
            start_m=np.array(target),
            end_m=np.array(target),
            phase="HOVER",
        )
        self.segments.extend([self.current, self.hold])
        if np.linalg.norm(target - self.goal) < 1e-10:
            self.arrivals[0] = (
                self.current.end_s + self.settings["minimum_hold_s"],
                self.goal.copy(),
            )


class ObservedNavigator:
    def __init__(self, protocol, start, goal, source, limits, event=lambda item: None):
        self.protocol, self.settings, self.source = protocol, protocol["navigation"], source
        self.map = ObservedMap(protocol)
        self.plan = OnlineReference(start, goal, self.settings, limits)
        self.event = event
        self.pending = None
        self.last_sequence = -1
        self.last_depth_time = None
        self.frames = self.plans = self.replans = self.observation_path_changes = 0
        self.maximum_planning_wall_s = 0.0
        self.executed_reference_length = 0.0
        self.status = "REPLAN"
        self.settled = 0.0
        self.failed_scans = 0
        self.last_attempt_cycle = -1
        self.bootstrap_done = False
        self.map_revision_at_plan = -1
        self.remaining_route = []
        self.committed_points = [list(start)]
        self.scene_revision = 0
        self.first_motion_at = None
        self.certificate_nodes = 0
        self.visits = {tuple(start): 1}
        self.frontier_moves = 0

    def receive(self, packet):
        if self.pending is not None:
            raise NavigationRejected("UNCONSUMED_DEPTH_PACKET")
        self.pending = packet

    def ingest(self, step, state, source):
        if source != self.source:
            raise NavigationRejected("LOCALIZATION_SOURCE_REJECTED")
        packet = self.pending
        if packet is not None:
            if (
                not isinstance(packet, DepthFrame)
                or packet.source != self.protocol["sensor"]["source"]
                or packet.sample_index != step.step_index
                or abs(packet.timestamp_s - step.time_s) > 1e-10
                or packet.sequence <= self.last_sequence
                or abs(
                    packet.scan_roll_rad
                    - math.radians(
                        self.protocol["sensor"].get("scan_roll_pattern_deg", [0.0])[
                            (packet.sequence // 6)
                            % len(self.protocol["sensor"].get("scan_roll_pattern_deg", [0.0]))
                        ]
                    )
                )
                > 1e-12
                or packet.view_index != packet.sequence % 6
                or np.any(packet.ranges_m > self.protocol["sensor"]["range_m"] + 1e-10)
                or len(packet.ranges_m)
                != self.protocol["sensor"]["width"] * self.protocol["sensor"]["height"]
            ):
                raise NavigationRejected("DEPTH_TIMESTAMP_REJECTED")
            self.pending = None
            self.last_sequence = packet.sequence
            self.last_depth_time = packet.timestamp_s
            new = self.map.update(packet, state, source)
            self.frames += 1
            if new:
                self.scene_revision += 1
            self.event(
                {
                    "kind": "depth_map_update",
                    "time_s": step.time_s,
                    "frame_sequence": packet.sequence,
                    "localization_source": source,
                    "pose_timestamp_s": step.time_s,
                    "position_used_enu_m": state.position_world_m.tolist(),
                    "attitude_used_wxyz": state.attitude_wb.tolist(),
                    "new_voxels": new,
                    "map_revision": self.map.revision,
                }
            )
        if (
            self.last_depth_time is None
            or step.time_s - self.last_depth_time
            > self.protocol["sensor"]["missing_timeout_s"] + 1e-10
        ):
            raise NavigationRejected("DEPTH_STALE_OR_MISSING")

    def control(self, step, state, source):
        self.ingest(step, state, source)
        segment, reference = self.plan.at(step.time_s)
        error = float(np.linalg.norm(state.position_world_m - reference.position_ref_world_m))
        speed = float(np.linalg.norm(state.velocity_world_mps))
        resting = segment.phase != "NAVIGATE"
        settled = (
            resting
            and error <= self.settings["settled_error_m"]
            and speed <= self.settings["settled_speed_mps"]
        )
        self.settled = self.settled + 0.01 if settled else 0.0
        if (
            resting
            and segment.phase == "HOVER"
            and step.time_s - segment.start_s > self.settings["maximum_hold_s"]
        ):
            raise NavigationRejected("SETTLE_TIMEOUT")
        if not self.bootstrap_done:
            self.bootstrap_done = self.map.bootstrap(self.settings)
            if not self.bootstrap_done:
                return
            self.event(
                {
                    "kind": "six_view_bootstrap",
                    "time_s": step.time_s,
                    "radius_m": self.map.spheres[-1][1],
                }
            )
        minimum_hold = 0.0 if segment.phase == "REPLAN" else self.settings["minimum_hold_s"]
        if (
            not resting
            or self.settled < self.settings["settled_dwell_s"]
            or step.time_s - segment.start_s < minimum_hold
        ):
            return
        if np.linalg.norm(reference.position_ref_world_m - self.plan.goal) < 1e-10:
            self.status = "COMPLETED"
            self.plan.hold = Segment(
                step.time_s,
                self.plan.time,
                self.plan.goal.copy(),
                self.plan.goal.copy(),
                "COMPLETED",
            )
            self.scene_revision += 1
            return
        cycle = self.last_sequence // 6
        if cycle == self.last_attempt_cycle:
            return
        self.last_attempt_cycle = cycle
        self._replan(step, reference.position_ref_world_m, state)

    def _replan(self, step, start, state):
        started = time.perf_counter()
        settings = self.protocol["planner"]
        if settings["timeout_s"] <= 0:
            raise NavigationRejected("TIMEOUT")
        try:
            result = plan_path(self.map, start, self.plan.goal, settings)
            path = result["lattice_path_enu_m"]
            candidates = [
                point
                for point in path[1:]
                if np.linalg.norm(np.array(point) - start) <= self.settings["horizon_m"] + 1e-10
                and self.map.line_free(start, point)
            ]
            target = None
            for point in reversed(candidates):
                if self.visits.get(tuple(point), 0) and not np.allclose(point, self.plan.goal):
                    continue
                admitted, nodes = self.map.certify(
                    start, point, self.settings["certificate_subdivision_depth"]
                )
                self.certificate_nodes += nodes
                if time.perf_counter() - started >= settings["timeout_s"]:
                    raise NavigationRejected("TIMEOUT")
                if admitted:
                    target = np.array(point)
                    break
            if target is None:
                target, path = self._frontier(start, started)
                if target is None:
                    raise PlanningRejected("NO_CERTIFIED_PROGRESS")
                self.frontier_moves += 1
        except PlanningRejected as error:
            if error.reason == "TIMEOUT":
                raise NavigationRejected("TIMEOUT") from error
            self.failed_scans += 1
            self.event(
                {
                    "kind": "local_plan_wait",
                    "time_s": step.time_s,
                    "reason": error.reason,
                    "failed_scans": self.failed_scans,
                }
            )
            if self.failed_scans >= self.settings["maximum_failed_scans"]:
                raise NavigationRejected("NO_CERTIFIED_PROGRESS") from error
            return
        self.failed_scans = 0
        elapsed = time.perf_counter() - started
        self.maximum_planning_wall_s = max(self.maximum_planning_wall_s, elapsed)
        if self.plans:
            self.replans += 1
            if self.map.revision > self.map_revision_at_plan and path != self.remaining_route:
                self.observation_path_changes += 1
        self.map_revision_at_plan = self.map.revision
        target_index = (
            path.index(tuple(target)) if tuple(target) in path else path.index(target.tolist())
        )
        self.remaining_route = path[target_index:]
        self.plans += 1
        self.executed_reference_length += float(np.linalg.norm(target - start))
        if self.executed_reference_length > self.settings["maximum_executed_path_m"]:
            raise NavigationRejected("PATH_LENGTH_LIMIT")
        self.plan.commit(step.time_s, target)
        self.map.spheres.append((target.copy(), self.map.radius))
        self.committed_points.append(target.tolist())
        key = tuple(target)
        self.visits[key] = self.visits.get(key, 0) + 1
        self.scene_revision += 1
        self.settled = 0.0
        self.status = "NAVIGATE"
        if self.first_motion_at is None:
            self.first_motion_at = step.time_s
        self.event(
            {
                "kind": "certified_local_plan",
                "time_s": step.time_s,
                "start_enu_m": start.tolist(),
                "target_enu_m": target.tolist(),
                "map_revision": self.map.revision,
                "source": self.source,
                "planning_wall_s": elapsed,
                "frame_sequences": [view.packet.sequence for view in self.map.evidence_views],
                "accepted_position_enu_m": state.position_world_m.tolist(),
                "route": path,
                "frontier_moves": self.frontier_moves,
            }
        )

    def _frontier(self, start, started):
        settings = self.protocol["planner"]
        grid = settings["grid_m"]
        points = []
        for axis in (0, 1):
            for sign in (-1, 1):
                for count in range(1, round(self.settings["horizon_m"] / grid) + 1):
                    point = start.copy()
                    point[axis] += sign * count * grid
                    if self.map.line_free(start, point):
                        points.append(point)
        points.sort(
            key=lambda p: (
                self.visits.get(tuple(p), 0),
                float(np.linalg.norm(p - self.plan.goal) + np.linalg.norm(p - start)),
                tuple(p),
            )
        )
        for point in points:
            remaining = settings["timeout_s"] - (time.perf_counter() - started)
            if remaining <= 0:
                raise NavigationRejected("TIMEOUT")
            admitted, nodes = self.map.certify(
                start, point, self.settings["certificate_subdivision_depth"]
            )
            self.certificate_nodes += nodes
            if not admitted:
                continue
            try:
                future = plan_path(
                    self.map, point, self.plan.goal, {**settings, "timeout_s": remaining}
                )
            except PlanningRejected as error:
                if error.reason == "TIMEOUT":
                    raise NavigationRejected("TIMEOUT") from error
                continue
            if time.perf_counter() - started >= settings["timeout_s"]:
                raise NavigationRejected("TIMEOUT")
            return point, [tuple(start), *future["lattice_path_enu_m"]]
        return None, []

    def report(self):
        return {
            "depth_frames": self.frames,
            "map_revisions": self.map.revision,
            "observed_voxels": len(self.map.cells),
            "local_plans": self.plans,
            "replans_after_initial": self.replans,
            "observation_path_changes": self.observation_path_changes,
            "maximum_planning_wall_s": self.maximum_planning_wall_s,
            "certification_nodes": self.certificate_nodes,
            "executed_reference_length_m": self.executed_reference_length,
            "first_motion_at_s": self.first_motion_at,
            "status": self.status,
            "localization_source": self.source,
            "truth_geometry_input": "ABSENT_FROM_NAVIGATOR_INTERFACE",
            "certified_frontier_moves": self.frontier_moves,
        }
