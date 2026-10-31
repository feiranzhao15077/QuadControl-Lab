"""Prestart task sanity checks and ordered goals; no truth-obstacle admission oracle."""

from __future__ import annotations

import copy
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from navigation.forest import ForestMission, canonical
from navigation.forest import configuration as forest_configuration
from navigation.mission import MissionCoordinator
from navigation.reference import Segment

SCHEMA = "quadcontrol.mission-task.v1"
DISPLAY_SCHEMA = "quadcontrol.mission-task-display.v1"
AUTHORITY = "PRESTART_TASK_SELECTION_ONLY"


@dataclass(frozen=True, slots=True)
class MissionTask:
    waypoints: tuple[tuple[float, float, float], ...]

    def payload(self):
        return {"schema": SCHEMA, "waypoints": [
            {"position_enu_m": list(point)} for point in self.waypoints
        ]}

    @property
    def sha256(self):
        return hashlib.sha256(canonical(self.payload()).encode()).hexdigest()


def validate_task(payload, *, start, height=2.5, grid=.5, path_limit=20.0) -> MissionTask:
    if not isinstance(payload, dict) or set(payload) != {"schema", "waypoints"}:
        raise ValueError("TASK_FIELDS: expected schema and waypoints only")
    if payload["schema"] != SCHEMA:
        raise ValueError("TASK_SCHEMA: unsupported task version")
    points = payload["waypoints"]
    if not isinstance(points, list) or not 1 <= len(points) <= 4:
        raise ValueError("TASK_COUNT: provide 1 to 4 waypoints")
    normalized = []
    previous = tuple(start)
    distance = 0.0
    for item in points:
        if not isinstance(item, dict) or set(item) != {"position_enu_m"}:
            raise ValueError("WAYPOINT_FIELDS: expected position_enu_m only")
        point = item["position_enu_m"]
        if not isinstance(point, list) or len(point) != 3 or any(
            type(x) not in (int, float) or not math.isfinite(x) for x in point
        ):
            raise ValueError("WAYPOINT_FINITE: three finite numeric ENU coordinates required")
        if any(not -8 <= point[a] <= 8 for a in (0, 1)):
            raise ValueError("TASK_GEOFENCE: east/north must be within -8 to 8 m")
        if abs(point[2] - height) > 1e-12:
            raise ValueError("TASK_HEIGHT: this mode uses the 2.5 m flight plane")
        if any(abs(x / grid - round(x / grid)) > 1e-12 for x in point):
            raise ValueError("TASK_GRID: waypoints must lie on the 0.5 m grid")
        current = tuple(round(float(x) / grid) * grid for x in point)
        leg = math.dist(previous, current)
        if leg < 1e-12:
            raise ValueError("TASK_DUPLICATE: consecutive waypoints/start must differ")
        distance += leg
        normalized.append(current)
        previous = current
    if not 2.0 - 1e-12 <= distance <= path_limit + 1e-12:
        raise ValueError("TASK_LENGTH: straight-line route lower bound must be 2 to 20 m")
    return MissionTask(tuple(normalized))


class OperatorCoordinator(MissionCoordinator):
    def __init__(self, navigator, settings, initial, ground_target, task):
        super().__init__(navigator, settings, initial, ground_target)
        self.task = task
        self.target_index = 0
        self.reached = []
        if len(task.waypoints) > 1:
            self._select_goal(0.0)

    def _select_goal(self, t):
        # Same leg-local reset policy as PatrolCoordinator._select_target.
        nav = self.nav
        point = nav.plan.hold.end_m.copy()
        nav.plan.goal = np.array(self.task.waypoints[self.target_index])
        nav.plan.arrivals[0] = (math.inf, nav.plan.goal.copy())
        nav.plan.current = nav.plan.hold = Segment(t, nav.plan.time, point, point.copy(), "HOVER")
        nav.status, nav.settled, nav.failed_scans = "REPLAN", 0.0, 0
        nav.last_attempt_cycle, nav.remaining_route = -1, []
        nav.visits = {tuple(point): 1}
        nav.scene_revision += 1

    def goal_reached(self, step, state):
        # The inherited navigator already required accepted-estimate goal dwell.
        item = {
            "kind": "operator_waypoint_reached", "time_s": step.time_s,
            "index": self.target_index,
            "target_enu_m": list(self.task.waypoints[self.target_index]),
            "source": self.source, "position_used_enu_m": state.position_world_m.tolist(),
            "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
            "task_sha256": self.task.sha256,
        }
        self.reached.append(item)
        self.event(item)
        if self.target_index + 1 == len(self.task.waypoints):
            super().goal_reached(step, state)
            return
        self.target_index += 1
        self._select_goal(step.time_s)
        self.segment = None
        self.transition("HOVER", step.time_s, "OPERATOR_WAYPOINT_ACCEPTED_NEXT_GOAL")

    def report(self):
        return {**super().report(), "operator_task": {
            "task_sha256": self.task.sha256, "target_index": self.target_index,
            "completed_waypoints": self.reached, "map_reset_count": 0,
            "cumulative_budget_reset_count": 0,
        }}


class OperatorMission(ForestMission):
    def __init__(self, protocol, original_case, task, request_id):
        spec, _, _ = forest_configuration(protocol["guarded_forest"]["level"])
        original_spec_hash = protocol["forest_spec_sha256"]
        spec = copy.deepcopy(spec)
        spec["geometry_source_protocol_id"] = spec["protocol_id"]
        spec["protocol_id"] = "operator-prestart-L2-v1"
        spec["goal_m"] = list(task.waypoints[-1])
        spec["operator_task_sha256"] = task.sha256
        protocol["forest_spec_sha256"] = hashlib.sha256(canonical(spec).encode()).hexdigest()
        case = copy.deepcopy(original_case)
        case.update(id="operator-" + task.sha256[:16], goal_m=list(task.waypoints[-1]))
        protocol["reachable"] = [case]
        protocol["protocol_id"] = "operator-prestart-task-v1"
        protocol["operator_task"] = {
            **task.payload(), "sha256": task.sha256, "source_request_id": request_id,
            "geometry_source_spec_sha256": original_spec_hash,
            "admission": "SANITY_ONLY_OBSTACLES_AND_REACHABILITY_UNASSESSED",
        }
        base_path = Path(__file__).resolve().parents[1]
        base = json.loads((base_path / "configs/autonomy/phase2_truth_navigation.json").read_text())
        self.task, self.operator_spec = task, spec
        super().__init__(spec, protocol, case, True, base)

    def reference(self, initial_position, base):
        target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - .02
        self.coordinator = OperatorCoordinator(
            self.navigator, self.protocol["mission"], initial_position, target, self.task
        )
        return self.coordinator.reference

    def open(self, path, event):
        super().open(path, event)
        (path / "operator-scene-spec.json").write_text(canonical(self.operator_spec) + "\n")
        (path / "operator-task.json").write_text(canonical(self.protocol["operator_task"]) + "\n")
        event({"kind": "operator_task_selected", "time_s": 0.0,
               **self.protocol["operator_task"]})

    def finish(self):
        super().finish()
        if len(self.coordinator.reached) != len(self.task.waypoints):
            raise RuntimeError("OPERATOR_WAYPOINT_ORDER_INCOMPLETE")
