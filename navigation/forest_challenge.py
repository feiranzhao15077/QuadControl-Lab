"""Level 3 scene composition; the existing plant, navigator and FSM remain authoritative."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

from navigation.forest import ROOT, ForestMission, canonical
from navigation.full_mission import configuration as mission_configuration

SPEC = ROOT / "configs/autonomy/forest_level3.json"


def catalogue():
    return json.loads(SPEC.read_text(encoding="utf-8"))


def configuration(case_id):
    catalog = catalogue()
    row = next((r for r in catalog["cases"] if r["id"] == case_id), None)
    if row is None:
        raise ValueError("Unknown frozen Level 3 case")
    spec = {**copy.deepcopy(catalog["common"]), **copy.deepcopy(row)}
    base = SPEC.parent / "phase6_mission.json"
    if hashlib.sha256(base.read_bytes()).hexdigest() != spec["base_mission_protocol_sha256"]:
        raise ValueError("Level 3 mission dependency changed")
    geometry = [{k: r[k] for k in ("id", "min_enu_m", "max_enu_m")} for r in spec["obstacles"]]
    if hashlib.sha256(canonical(geometry).encode()).hexdigest() != spec["geometry_sha256"]:
        raise ValueError("Frozen Level 3 geometry changed")
    ids = [r["id"] for r in spec["obstacles"]]
    declared = [v for t in spec["trees"] for v in t["component_ids"]]
    if sorted(ids) != sorted(declared) or len(set(ids)) != len(ids):
        raise ValueError("Tree/solid identities differ")
    protocol = copy.deepcopy(mission_configuration())
    if any(spec[k] != protocol[k] for k in ("world_min_enu_m", "world_max_enu_m")):
        raise ValueError("Forest bounds differ from mission bounds")
    protocol.update(
        protocol_id=spec["protocol_id"],
        frozen_before_first_experiment=spec["frozen_before_physical_runs"],
        forest_spec_sha256=hashlib.sha256(canonical(spec).encode()).hexdigest(),
        forest_catalog_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    )
    case = {k: spec[k] for k in ("id", "start_m", "goal_m", "obstacles")}
    protocol["reachable"] = [case]
    return spec, protocol, case


def run_case(case_id, estimated=False, output_root=None):
    from navigation.benchmark import run_scenario

    spec, protocol, case = configuration(case_id)
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, estimated, base)
    folder = (output_root or ROOT / "results/autonomy/forest_level3") / (
        "forest3-case-" + uuid.uuid4().hex
    )
    folder.mkdir(parents=True)
    try:
        run_scenario(case_id, estimated=estimated, mission=mission, output_root=folder)
    except BaseException as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2)
        )
    paths = list(folder.glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Level 3 run did not produce one plant manifest")
    m = json.loads(paths[0].read_text())
    expected_failure = (
        spec["expected_terminal"] == "FAILED"
        and m["status"] == "FAILED"
        and spec["expected_reason"] in m["reason"]
    )
    result = {
        "case_id": case_id,
        "feedback_source": m["observation_source"],
        "status": m["status"],
        "reason": m["reason"],
        "manifest": str(paths[0]),
        "catalog_sha256": protocol["forest_catalog_sha256"],
        "expected_failure": expected_failure,
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--estimated", action="store_true")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    result = run_case(args.scenario, args.estimated, args.output_root)
    if result["status"] != "COMPLETED" and not result["expected_failure"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
