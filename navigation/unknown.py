"""Composition root keeps privileged range/audit owners outside the navigator."""

import copy
import hashlib
import json
import traceback
import uuid
from dataclasses import replace
from pathlib import Path

import numpy as np

from navigation.depth import FiniteFovDepthSensor
from navigation.online import NavigationRejected, ObservedNavigator
from navigation.world import ContinuousAudit, World

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "configs/autonomy/phase5_observed_map.json"


def configuration():
    protocol = json.loads(PROTOCOL.read_text())
    for name, key in (
        ("phase2_truth_navigation.json", "base_protocol_sha256"),
        ("phase3_estimated_navigation.json", "estimated_protocol_sha256"),
        ("phase4_known_map.json", "known_map_protocol_sha256"),
    ):
        if hashlib.sha256((PROTOCOL.parent / name).read_bytes()).hexdigest() != protocol[key]:
            raise ValueError("Observed-map base protocol changed")
    return protocol


def navigator_settings(protocol):
    return {
        key: copy.deepcopy(protocol[key])
        for key in (
            "sensor",
            "navigation",
            "mapping",
            "world_min_enu_m",
            "world_max_enu_m",
            "body_envelope_radius_m",
            "minimum_surface_clearance_m",
            "tracking_budget_m",
            "braking_reserve_m",
            "planner",
            "gates",
        )
    }


class ObservedMission:
    online = True

    def __init__(self, case, protocol, estimated, base):
        self.protocol = protocol
        self.scenario = {
            "id": case["id"],
            "initial_position_m": case["start_m"],
            "initial_velocity_mps": [0.0, 0.0, 0.0],
            "start_on_ground": False,
            "land": False,
        }
        self.world = World(case, protocol)
        self.depth_sensor = FiniteFovDepthSensor(self.world, protocol["sensor"])
        self.audit = ContinuousAudit(self.world)
        settings = navigator_settings(protocol)
        if case["id"] == "planning_timeout":
            settings["planner"]["timeout_s"] = 0.0
        limits = {**base["reference_limits"], **protocol["reference_limit_overrides"]}
        self.navigator = ObservedNavigator(
            settings,
            case["start_m"],
            case["goal_m"],
            "ESTIMATED" if estimated else "IDEAL_BENCHMARK",
            limits,
        )
        self.planning = {"mode": "OBSERVED_MAP_ONLY", "initial_occupancy_count": 0}
        self.case = case
        self.first_seen = {}
        self.streams = []
        self.saved_scenes = set()
        self.scene_revision = -1
        self._raw = ""
        self._sha = ""
        self._scene()

    def reference(self, initial_position, base):
        if not np.allclose(initial_position, self.case["start_m"], atol=1e-12, rtol=0):
            raise ValueError("Observed mission initialization changed")
        return self.navigator.plan

    def open(self, path, event):
        self.navigator.event = event
        self.depth_log = (path / "depth.jsonl").open("x", encoding="utf-8")
        self.audit_log = (path / "depth-audit.jsonl").open("x", encoding="utf-8")
        self.scene_log = (path / "scenes.jsonl").open("x", encoding="utf-8")
        self.streams = [self.depth_log, self.audit_log, self.scene_log]
        (path / "audit-world.json").write_text(
            json.dumps(
                {
                    "obstacles": [box.document() for box in self.world.boxes],
                    "access": "SENSOR_GENERATION_AND_INDEPENDENT_AUDIT_ONLY",
                },
                indent=2,
            )
        )
        self._scene(force=True)

    def sample_depth(self, step, committed):
        stride = round(self.protocol["sensor"]["period_s"] / 0.001)
        if step.step_index % stride:
            return
        packet = self.depth_sensor.sample(step, committed)
        for identity in self.depth_sensor.latest_audit["first_hit_ids"]:
            if identity not in {"NONE", "WORLD_BOUNDARY"} and identity not in self.first_seen:
                self.first_seen[identity] = {
                    "time_s": step.time_s,
                    "translation_m": float(
                        np.linalg.norm(committed.vector[:3] - np.array(self.case["start_m"]))
                    ),
                }
        if self.case["id"] == "depth_stale" and step.time_s >= self.case.get("fault_at_s", float("inf")) - 1e-10:
            packet = replace(packet, timestamp_s=max(0.0, packet.timestamp_s - 0.15))
        if hasattr(self, "transform_depth"):
            packet = self.transform_depth(step, packet)
        self.depth_log.write(json.dumps(packet.document()) + "\n")
        self.depth_log.flush()
        self.audit_log.write(json.dumps(self.depth_sensor.latest_audit) + "\n")
        self.audit_log.flush()
        self.navigator.receive(packet)

    def _scene(self, force=False):
        if self.scene_revision == self.navigator.scene_revision and not force:
            return
        raw, _ = self.world.payload(self.navigator.committed_points)
        data = json.loads(raw)
        data.update(
            map_source="SENSOR_OBSERVED_MAP_WITH_AUDIT_TRUTH",
            map_revision=self.navigator.map.revision,
            observed_voxel_count=len(self.navigator.map.cells),
            local_plans=self.navigator.plans,
            sensor_range_m=self.protocol["sensor"]["range_m"],
            sensor_fov_deg=120.0,
            observed_points=[
                {"position_enu_m": [(x + 0.5) * self.navigator.map.grid for x in cell]}
                for cell in sorted(self.navigator.map.cells)
                if abs(
                    (cell[2] + 0.5) * self.navigator.map.grid
                    - self.protocol["navigation"]["cruise_height_m"]
                )
                < 1.5
            ][:128],
        )
        self._raw = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
        self._sha = hashlib.sha256(self._raw.encode()).hexdigest()
        self.scene_revision = self.navigator.scene_revision
        if self.streams and self._sha not in self.saved_scenes:
            self.scene_log.write(json.dumps({"sha256": self._sha, "json": self._raw}) + "\n")
            self.scene_log.flush()
            self.saved_scenes.add(self._sha)

    @property
    def world_json(self):
        self._scene()
        return self._raw

    @property
    def world_sha256(self):
        self._scene()
        return self._sha

    def finish(self):
        report = self.navigator.report()
        gates = self.protocol["gates"]
        if report["status"] != "COMPLETED":
            raise NavigationRejected("MISSION_DEADLINE")
        if (
            report["replans_after_initial"] < gates["minimum_replans_after_initial"]
            or report["map_revisions"] < gates["minimum_map_revisions"]
        ):
            raise NavigationRejected("INSUFFICIENT_OBSERVED_REPLANNING")
        if not self.first_seen:
            raise NavigationRejected("NO_OBSTACLE_DISCOVERED")
        if self.case["id"] == "occluded_pair":
            hidden = self.first_seen.get("hidden_tower", {})
            if (
                hidden.get("translation_m", 0)
                < gates["occluded_pair_late_discovery_minimum_translation_m"]
                or report["observation_path_changes"]
                < gates["occluded_pair_observation_path_changes"]
            ):
                raise NavigationRejected("OCCLUSION_REPLANNING_NOT_DEMONSTRATED")

    def close(self):
        for stream in self.streams:
            stream.close()

    def report(self):
        return {**self.navigator.report(), "sensor_audit_first_seen": self.first_seen}


def run_case(case_id, estimated=False, output_root=None):
    from navigation.benchmark import run_scenario

    protocol = configuration()
    case = next(
        (
            copy.deepcopy(row)
            for row in protocol["reachable"] + protocol["rejections"]
            if row["id"] == case_id
        ),
        None,
    )
    if case is None:
        raise ValueError("Unknown frozen observed-map case")
    if "template" in case:
        template = next(row for row in protocol["reachable"] if row["id"] == case["template"])
        case = {**copy.deepcopy(template), **case}
    base = json.loads((PROTOCOL.parent / "phase2_truth_navigation.json").read_text())
    mission = ObservedMission(case, protocol, estimated, base)
    folder = (output_root or ROOT / "results/autonomy/phase5") / (
        "observed-case-" + uuid.uuid4().hex
    )
    folder.mkdir(parents=True, exist_ok=False)
    try:
        result = run_scenario(case_id, estimated=estimated, mission=mission, output_root=folder)
    except Exception as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2)
        )
        manifests = list(folder.glob("*/manifest.json"))
        if len(manifests) != 1:
            raise
        data = json.loads(manifests[0].read_text())
        result = {
            "status": data["status"],
            "reason": data["reason"],
            "manifest": str(manifests[0]),
            "trajectory": str(manifests[0].with_name("trajectory.csv")),
        }
    result.update(case_id=case_id, feedback_source="ESTIMATED" if estimated else "IDEAL_BENCHMARK")
    if "expected" in case:
        result["expected_rejection"] = (
            case["expected"] in result["reason"] and result["status"] == "FAILED"
        )
    with (folder / "result.json").open("x") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps({"observed_case_result": str(folder / "result.json"), **result}), flush=True)
    return result


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="observed_detour")
    parser.add_argument("--estimated", action="store_true")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    result = run_case(args.scenario, args.estimated, args.output_root)
    if result["status"] != "COMPLETED" and not result.get("expected_rejection"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
