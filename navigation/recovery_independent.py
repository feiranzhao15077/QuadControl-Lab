"""Unseen frozen forests and fault combinations; reuse the accepted recovery model."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT, run_scenario
from navigation.forest import canonical
from navigation.recovery_revision import RevisedLandingMission
from navigation.recovery_revision import configuration as revision_configuration

SPEC = ROOT / "configs/autonomy/recovery_independent_v1.json"


def specification_path(case_id):
    return SPEC


def configuration(case_id):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Independent recovery dependency changed: {name}")
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, _, protocol, _, _ = revision_configuration("revision_1_40")
    forest = copy.deepcopy(next(s for s in spec["scenes"] if s["id"] == task["scene_id"]))
    geometry = [{k: b[k] for k in ("id", "min_enu_m", "max_enu_m")} for b in forest["obstacles"]]
    assert hashlib.sha256(canonical(geometry).encode()).hexdigest() == forest["geometry_sha256"]
    case = {k: copy.deepcopy(forest[k]) for k in ("id", "start_m", "goal_m", "obstacles")}
    protocol.update(
        protocol_id=spec["protocol_id"],
        reachable=[case],
        forest_spec_sha256=hashlib.sha256(canonical(forest).encode()).hexdigest(),
        recovery_landing_task=copy.deepcopy(task),
        recovery_independent_protocol_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    )
    protocol["position_transport"]["start_s"] = task["primary_dropout_start_s"]
    protocol["measurement_noise"]["seed"] = task["noise_seed"]
    protocol["position_recovery"]["backup_seed"] = task["backup_seed"]
    protocol["position_recovery"]["backup_dropout_start_s"] = task["backup_dropout_start_s"]
    protocol["guarded_forest"]["geometry_sha256"] = forest["geometry_sha256"]
    protocol["independent_landing_scene_id"] = forest["id"]
    low = np.array(protocol["world_min_enu_m"])
    high = np.array(protocol["world_max_enu_m"])
    grid = protocol["planner"]["grid_m"]
    for name in ("start_m", "goal_m"):
        point = np.array(case[name])
        if not np.allclose(low + np.round((point - low) / grid) * grid, point, rtol=0, atol=1e-10):
            raise ValueError("Independent recovery point is off the planning lattice")
        if not np.all((point >= low) & (point <= high)):
            raise ValueError("Independent recovery point is outside world bounds")
    return spec, task, protocol, case, forest


def run_case(case_id, output_root):
    spec, task, protocol, case, forest = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RevisedLandingMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("independent-case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    result_path = folder / "result.json"
    result_path.write_text(json.dumps({"case_id": case_id, "status": "RUNNING"}, indent=2))
    try:
        run_scenario(
            case_id,
            estimated=True,
            mission=mission,
            output_root=folder / "flight",
            measurement_noise=protocol["measurement_noise"],
        )
    except Exception as error:
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        error_text = repr(error)
    else:
        error_text = None
    paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Expected exactly one independent recovery manifest")
    manifest = json.loads(paths[0].read_text(encoding="utf-8"))
    result = {
        "case_id": case_id,
        "expectation": task["expectation"],
        "status": manifest["status"],
        "reason": manifest["reason"],
        "exception": error_text,
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "scope": spec["scope"],
    }
    result_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({"result": str(result_path), **result}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run_case(args.case, args.output_root)


if __name__ == "__main__":
    main()
