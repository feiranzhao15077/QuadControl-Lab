"""Frozen forest levels: composition/render metadata never enter the navigator."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

from navigation.full_mission import FullMission, SupportPlaneFilteredDepth
from navigation.full_mission import configuration as mission_configuration
from navigation.unknown import ROOT
from navigation.world import ContinuousAudit, World

SPEC = ROOT / "configs/autonomy/forest_level1.json"


def specification_path(level=1):
    if level not in (1, 2):
        raise ValueError("Only forest levels 1 and 2 are implemented")
    return ROOT / f"configs/autonomy/forest_level{level}.json"


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def configuration(level=1):
    spec_file = specification_path(level)
    spec = json.loads(spec_file.read_text(encoding="utf-8"))
    base_file = spec_file.parent / "phase6_mission.json"
    if hashlib.sha256(base_file.read_bytes()).hexdigest() != spec["base_mission_protocol_sha256"]:
        raise ValueError("Forest mission dependency changed")
    geometry = [{k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in spec["obstacles"]]
    if hashlib.sha256(canonical(geometry).encode()).hexdigest() != spec["geometry_sha256"]:
        raise ValueError("Frozen forest geometry changed")
    ids = [row["id"] for row in spec["obstacles"]]
    declared = [identity for tree in spec["trees"] for identity in tree["component_ids"]]
    if sorted(ids) != sorted(declared) or len(set(ids)) != len(ids):
        raise ValueError("Tree components do not match the authoritative solids")
    protocol = copy.deepcopy(mission_configuration())
    if any(spec[key] != protocol[key] for key in ("world_min_enu_m", "world_max_enu_m")):
        raise ValueError("Forest bounds differ from the authoritative mission bounds")
    protocol.update(
        protocol_id=spec["protocol_id"],
        frozen_before_first_experiment=spec["frozen_before_physical_runs"],
        forest_spec_sha256=hashlib.sha256(spec_file.read_bytes()).hexdigest(),
    )
    case = {
        "id": "forest_level1_sparse" if level == 1 else "forest_level2_clustered",
        "start_m": spec["start_m"],
        "goal_m": spec["goal_m"],
        "obstacles": spec["obstacles"],
    }
    protocol["reachable"] = [case]
    return spec, protocol, case


class ForestWorld(World):
    def __init__(self, case, protocol, spec):
        super().__init__(case, protocol)
        self.spec = spec
        self.spec_sha256 = protocol["forest_spec_sha256"]
        self.visual = {row["id"]: row for row in spec["obstacles"]}

    def payload(self, points):
        raw, _ = super().payload(points)
        scene = json.loads(raw)
        for box in scene["obstacles"]:
            visual = self.visual[box["id"]]
            box.update(role=visual["role"], color_rgb=visual["color_rgb"])
        scene["forest"] = {
            "level": self.spec["level"],
            "tree_count": len(self.spec["trees"]),
            "seed": self.spec["seed"],
            "style": self.spec["style"],
            "geometry_sha256": self.spec["geometry_sha256"],
            "spec_sha256": self.spec_sha256,
            "tree_ids": [t["id"] for t in self.spec["trees"]],
            "component_ids": [box.id for box in self.boxes],
            "takeoff_center_enu_m": [*self.spec["start_m"][:2], 0.0],
            "landing_center_enu_m": [*self.spec["goal_m"][:2], 0.0],
            "clearing_radius_m": self.spec["clearing_radius_m"],
            "sensor_source": "SIMULATED_SUPPORT_PLANE_FILTERED_VOLUME_DEPTH",
            "access": "DISPLAY_AND_INDEPENDENT_AUDIT_ONLY",
        }
        raw = canonical(scene)
        return raw, hashlib.sha256(raw.encode()).hexdigest()


class ForestMission(FullMission):
    def __init__(self, spec, protocol, case, estimated, base):
        super().__init__(case, protocol, estimated, base)
        self.world = ForestWorld(case, protocol, spec)
        self.audit = ContinuousAudit(self.world)
        self.depth_sensor = SupportPlaneFilteredDepth(
            self.world, protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
        )
        self.planning["development_scene"] = spec["protocol_id"]
        self.planning["forest_geometry_sha256"] = spec["geometry_sha256"]
        self._scene(force=True)


def run_case(estimated=False, output_root=None, level=1):
    from navigation.benchmark import run_scenario

    spec_file = specification_path(level)
    spec, protocol, case = configuration(level)
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, estimated, base)
    folder = (output_root or ROOT / f"results/autonomy/forest_level{level}") / (
        "forest-case-" + uuid.uuid4().hex
    )
    folder.mkdir(parents=True)
    try:
        run_scenario(case["id"], estimated=estimated, mission=mission, output_root=folder)
    except BaseException as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2),
            encoding="utf-8",
        )
    paths = list(folder.glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Forest run did not create exactly one plant manifest")
    m = json.loads(paths[0].read_text())
    result = {
        "case_id": case["id"],
        "feedback_source": m["observation_source"],
        "status": m["status"],
        "reason": m["reason"],
        "manifest": str(paths[0]),
        "forest_spec_sha256": hashlib.sha256(spec_file.read_bytes()).hexdigest(),
        "geometry_sha256": spec["geometry_sha256"],
        "metrics": m["metrics"],
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--estimated", action="store_true")
    parser.add_argument("--level", type=int, choices=(1, 2), default=1)
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    if run_case(args.estimated, args.output_root, args.level)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
