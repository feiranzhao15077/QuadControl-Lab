"""Explicit bounded measurement rejection, with unchanged physical flight gates."""

import argparse
import hashlib
import json
from pathlib import Path

from navigation.covariance_development import configuration as base_configuration
from navigation.forest import ROOT
from navigation.noise_development import run_case

SPEC = ROOT / "configs/autonomy/guarded_covariance_v1.json"


def configuration(case_id):
    spec = json.loads(SPEC.read_text())
    assert hashlib.sha256((ROOT / spec["base_protocol"]).read_bytes()).hexdigest() == spec[
        "base_protocol_sha256"
    ]
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, row, protocol, case = base_configuration(task["base_covariance_task_id"])
    protocol["noise_development_task"] = task
    protocol["guarded_covariance"] = {
        "policy": spec["policy"],
        "initial_position_budget_m": protocol["sensor"]["position_budget_m"],
        "protocol_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    }
    return spec, row, protocol, case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, guarded=True)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
