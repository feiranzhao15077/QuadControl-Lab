"""Frozen, paired-map white-noise development; retains every failed flight."""

import argparse
import hashlib
import json
import traceback
import uuid
from pathlib import Path

from navigation.acceptance_v2 import configuration as base_configuration
from navigation.benchmark import run_scenario
from navigation.forest import ROOT
from navigation.full_mission import FullMission
from navigation.known_map import prepare

SPEC = ROOT / "configs/autonomy/sensor_noise_v1.json"


def configuration(case_id):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Frozen noise dependency changed: {name}")
    task = next((r for r in spec["tasks"] if r["id"] == case_id), None)
    if task is None:
        raise ValueError("Unknown frozen noise task")
    _catalog, row, protocol, case = base_configuration(task["base_case_id"])
    noise = {**spec["profiles"][task["profile"]], "seed": task["seed"]}
    protocol.update(
        noise_development_task=task,
        measurement_noise=noise,
        noise_development_protocol_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    )
    return spec, row, protocol, case


def run_case(case_id, output_root, *, bootstrap=False, takeoff=False, matching=False, guarded=False,
             forest=False):
    selected_configuration, selected_spec = configuration, SPEC
    if bootstrap:
        from navigation.bootstrap_development import SPEC as selected_spec
        from navigation.bootstrap_development import configuration as selected_configuration
    if takeoff:
        from navigation.takeoff_development import SPEC as selected_spec
        from navigation.takeoff_development import configuration as selected_configuration
    if matching:
        from navigation.covariance_development import SPEC as selected_spec
        from navigation.covariance_development import configuration as selected_configuration
    if guarded:
        from navigation.guarded_covariance_development import SPEC as selected_spec
        from navigation.guarded_covariance_development import configuration as selected_configuration
    if forest:
        from navigation.guarded_forest_development import configuration as selected_configuration
        from navigation.guarded_forest_development import specification_path

        selected_spec = specification_path(case_id)

    spec, row, protocol, case = selected_configuration(case_id)
    folder = output_root / ("noise-case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    record = {"task": protocol["noise_development_task"], "status": "RUNNING"}
    target = folder / "result.json"
    target.write_text(json.dumps(record, indent=2))
    try:
        if forest:
            from navigation.guarded_forest_development import make_mission

            mission = make_mission(protocol, case)
        elif row["map_mode"] == "KNOWN":
            mission = prepare(case, protocol)
        else:
            base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
            mission = FullMission(case, protocol, True, base)
        result = run_scenario(
            case_id,
            estimated=True,
            mission=mission,
            output_root=folder / "flight",
            measurement_noise=protocol["measurement_noise"],
        )
        record.update(result)
    except Exception as error:
        record.update(status="FAILED", reason=repr(error), traceback=traceback.format_exc())
        paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
        if paths:
            m = json.loads(paths[0].read_text())
            record.update(manifest=str(paths[0]), status=m["status"], reason=m["reason"])
    record.update(
        noise_protocol_sha256=hashlib.sha256(selected_spec.read_bytes()).hexdigest(),
        scope=spec["scope"],
    )
    target.write_text(json.dumps(record, indent=2))
    print(json.dumps({"result": str(target), "status": record["status"]}), flush=True)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    result = run_case(args.case, args.output_root)
    if result["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
