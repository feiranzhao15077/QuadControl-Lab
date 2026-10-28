"""Frozen heading-noise and fixed-bias development using retained recovery scenes."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import ROOT, run_scenario
from navigation.recovery_independent import configuration as independent_configuration
from navigation.recovery_revision import RevisedLandingMission

SPEC = ROOT / "configs/autonomy/heading_development_v1.json"


def specification_path(case_id):
    return SPEC


def configuration(case_id):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Independent recovery dependency changed: {name}")
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, _, protocol, case, forest = independent_configuration(task["base_case_id"])
    protocol.update(
        protocol_id=spec["protocol_id"],
        heading_perturbation={**spec["profiles"][task["profile"]], "seed": task["heading_seed"]},
        heading_development_task=copy.deepcopy(task),
        heading_development_protocol_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    )
    protocol["recovery_landing_task"] = {
        **protocol["recovery_landing_task"],
        "id": task["id"],
        "expectation": task["expectation"],
        "baseline_case": None,
    }
    return spec, {**protocol["recovery_landing_task"], **task}, protocol, case, forest


def run_case(case_id, output_root):
    spec, task, protocol, case, forest = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RevisedLandingMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("heading-case-" + uuid.uuid4().hex)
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
        raise RuntimeError("Expected exactly one heading development manifest")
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
