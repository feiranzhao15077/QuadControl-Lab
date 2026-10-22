"""Opt-in startup regression on the complete, unchanged bootstrap task catalog."""

import argparse
import copy
import hashlib
import json
from pathlib import Path

from navigation.bootstrap_development import configuration as base_configuration
from navigation.forest import ROOT
from navigation.noise_development import run_case

SPEC = ROOT / "configs/autonomy/takeoff_startup_v2.json"


def configuration(case_id):
    spec = json.loads(SPEC.read_text())
    assert (
        hashlib.sha256((ROOT / spec["base_protocol"]).read_bytes()).hexdigest()
        == spec["base_protocol_sha256"]
    )
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, row, protocol, case = base_configuration(task["base_bootstrap_task_id"])
    protocol = copy.deepcopy(protocol)
    protocol["mission"]["takeoff_startup"] = spec["takeoff_startup"]
    protocol["noise_development_task"] = task
    protocol["takeoff_development_protocol_sha256"] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    return spec, row, protocol, case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, takeoff=True)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
