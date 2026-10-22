"""Ordered inspection targets and return-home mission; no plant or truth-map control."""

import argparse
import copy
import hashlib
import json
import math
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.forest import ROOT, ForestMission, ForestWorld, canonical
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.full_mission import configuration as mission_configuration
from navigation.mission import MissionCoordinator
from navigation.reference import Segment
from navigation.world import ContinuousAudit

SPEC = ROOT / "configs/autonomy/forest_level4.json"


def configuration():
    spec = json.loads(SPEC.read_text())
    base = SPEC.parent / "phase6_mission.json"
    if hashlib.sha256(base.read_bytes()).hexdigest() != spec["base_mission_protocol_sha256"]:
        raise ValueError("Patrol mission dependency changed")
    geometry = [{k: b[k] for k in ("id", "min_enu_m", "max_enu_m")} for b in spec["obstacles"]]
    if hashlib.sha256(canonical(geometry).encode()).hexdigest() != spec["geometry_sha256"]:
        raise ValueError("Patrol geometry changed")
    ids = [b["id"] for b in spec["obstacles"]]
    declared = [v for t in spec["trees"] for v in t["component_ids"]]
    if len(set(ids)) != len(ids) or sorted(ids) != sorted(declared):
        raise ValueError("Patrol tree identities differ")
    targets = spec["patrol"]["targets"]
    if len(targets) != 4 or [t["kind"] for t in targets] != ["INSPECT"] * 3 + ["RETURN_HOME"]:
        raise ValueError("Patrol requires three inspections then return home")
    if targets[-1]["position_enu_m"] != spec["start_m"] or spec["goal_m"] != spec["start_m"]:
        raise ValueError("Landing must return to the declared launch site")
    if len({t["id"] for t in targets}) != len(targets):
        raise ValueError("Duplicate patrol target identity")
    protocol = copy.deepcopy(mission_configuration())
    if any(spec[k] != protocol[k] for k in ("world_min_enu_m", "world_max_enu_m")):
        raise ValueError("Patrol bounds differ")
    protocol.update(
        protocol_id=spec["protocol_id"],
        frozen_before_first_experiment=spec["frozen_before_physical_runs"],
        forest_spec_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        patrol=copy.deepcopy(spec["patrol"]),
    )
    case = {k: spec[k] for k in ("id", "start_m", "goal_m", "obstacles")}
    protocol["reachable"] = [case]
    return spec, protocol, case


class PatrolCoordinator(MissionCoordinator):
    def __init__(self, navigator, settings, initial, ground_target, patrol):
        super().__init__(navigator, settings, initial, ground_target)
        self.patrol = copy.deepcopy(patrol)
        self.targets = self.patrol["targets"]
        self.target_index = 0
        self.inspections = []
        self.target_events = []
        self.dwell_start = self.dwell_last = None
        self.goal_ready_at = None
        self._select_target(0.0)

    def _select_target(self, t):
        nav = self.nav
        point = nav.plan.hold.end_m.copy()
        nav.plan.goal = np.array(self.targets[self.target_index]["position_enu_m"])
        # Keep the shared arrival-list identity used by the scheduler's final gate.
        nav.plan.arrivals[0] = (math.inf, nav.plan.goal.copy())
        nav.plan.current = nav.plan.hold = Segment(t, nav.plan.time, point, point.copy(), "HOVER")
        nav.status = "REPLAN"
        nav.settled = 0.0
        nav.failed_scans = 0
        nav.last_attempt_cycle = -1
        nav.remaining_route = []
        # Visits are leg-local search hysteresis; map, certificates, path budget,
        # committed points, source identity and the mission clock remain cumulative.
        nav.visits = {tuple(point): 1}
        nav.scene_revision += 1
        self.dwell_start = self.dwell_last = self.goal_ready_at = None

    def goal_reached(self, step, state):
        target = self.targets[self.target_index]
        if self.goal_ready_at is None:
            self.goal_ready_at = step.time_s
            self.nav.scene_revision += 1
        tolerance = self.patrol
        valid = (
            np.linalg.norm(state.position_world_m - self.nav.plan.goal)
            <= tolerance["position_tolerance_m"]
            and np.linalg.norm(state.velocity_world_mps) <= tolerance["speed_tolerance_mps"]
        )
        self.event(
            {
                "kind": "patrol_dwell_sample",
                "time_s": step.time_s,
                "target_index": self.target_index,
                "source": self.source,
                "position_used_enu_m": state.position_world_m.tolist(),
                "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
            }
        )
        if not valid:
            self.dwell_start = self.dwell_last = None
            return
        if self.dwell_last is None or step.time_s - self.dwell_last > 0.010000001:
            self.dwell_start = step.time_s
        self.dwell_last = step.time_s
        if step.time_s - self.dwell_start < tolerance["dwell_s"] - 1e-9:
            return
        item = {
            "kind": "patrol_target_completed",
            "target_index": self.target_index,
            "target_id": target["id"],
            "target_kind": target["kind"],
            "target_enu_m": list(target["position_enu_m"]),
            "time_s": step.time_s,
            "dwell_start_s": self.dwell_start,
            "source": self.source,
            "position_used_enu_m": state.position_world_m.tolist(),
            "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
        }
        self.target_events.append(item)
        self.event(item)
        if target["kind"] == "INSPECT":
            self.inspections.append(target["id"])
            self.target_index += 1
            self._select_target(step.time_s)
            self.event(
                {
                    "kind": "patrol_target_selected",
                    "time_s": step.time_s,
                    "target_index": self.target_index,
                    "source": self.source,
                    "target": copy.deepcopy(self.targets[self.target_index]),
                }
            )
        else:
            super().goal_reached(step, state)
            self.nav.scene_revision += 1

    def progress(self):
        target = self.targets[self.target_index]
        phase = (
            "COMPLETE"
            if self.state == "COMPLETED"
            else "LANDING_HOME"
            if self.state == "LAND"
            else "FAILED"
            if self.state == "FAILED"
            else "INSPECTION_DWELL"
            if self.goal_ready_at is not None and target["kind"] == "INSPECT"
            else target["kind"]
        )
        return {
            "phase": phase,
            "target_id": target["id"],
            "target_index": self.target_index,
            "inspections_completed": len(self.inspections),
            "inspections_total": 3,
            "target_enu_m": list(target["position_enu_m"]),
            "targets": self.targets,
        }

    def report(self):
        return {
            **super().report(),
            "patrol": {
                **self.progress(),
                "completed_targets": self.target_events,
                "goal_change_policy": "ONLY_AFTER_CONTINUOUS_ACCEPTED_OBSERVATION_DWELL",
                "map_reset_count": 0,
                "cumulative_budget_reset_count": 0,
            },
        }


class PatrolWorld(ForestWorld):
    progress = None

    def payload(self, points):
        raw, _ = super().payload(points)
        data = json.loads(raw)
        if self.progress is not None:
            data["patrol"] = self.progress()
        raw = canonical(data)
        return raw, hashlib.sha256(raw.encode()).hexdigest()


class PatrolMission(ForestMission):
    def __init__(self, spec, protocol, case, estimated, base):
        super().__init__(spec, protocol, case, estimated, base)
        self.world = PatrolWorld(case, protocol, spec)
        self.world.progress = self.progress
        self.audit = ContinuousAudit(self.world)
        self.depth_sensor = SupportPlaneFilteredDepth(
            self.world, protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
        )
        self._scene(force=True)

    def progress(self):
        if self.coordinator is not None:
            return self.coordinator.progress()
        target = self.protocol["patrol"]["targets"][0]
        return {
            "phase": "READY",
            "target_id": target["id"],
            "target_index": 0,
            "inspections_completed": 0,
            "inspections_total": 3,
            "target_enu_m": target["position_enu_m"],
            "targets": self.protocol["patrol"]["targets"],
        }

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - 0.02
        self.coordinator = PatrolCoordinator(
            self.navigator,
            self.protocol["mission"],
            initial_position,
            ground_target,
            self.protocol["patrol"],
        )
        return self.coordinator.reference

    def landed(self, step):
        super().landed(step)
        self.navigator.scene_revision += 1

    def finish(self):
        super().finish()
        if len(self.coordinator.target_events) != 4 or len(self.coordinator.inspections) != 3:
            raise RuntimeError("PATROL_ORDER_INCOMPLETE")


def run_case(estimated=False, output_root=None):
    from navigation.benchmark import run_scenario

    spec, protocol, case = configuration()
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = PatrolMission(spec, protocol, case, estimated, base)
    folder = (output_root or ROOT / "results/autonomy/forest_level4") / (
        "patrol-case-" + uuid.uuid4().hex
    )
    folder.mkdir(parents=True)
    try:
        run_scenario(case["id"], estimated=estimated, mission=mission, output_root=folder)
    except BaseException as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2)
        )
    paths = list(folder.glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Patrol did not produce one formal plant manifest")
    m = json.loads(paths[0].read_text())
    result = {
        "case_id": case["id"],
        "feedback_source": m["observation_source"],
        "status": m["status"],
        "reason": m["reason"],
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--estimated", action="store_true")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    if run_case(args.estimated, args.output_root)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
