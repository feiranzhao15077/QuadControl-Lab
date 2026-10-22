"""Paired fixed-catalog covariance characterization, with unchanged safety gates."""

import argparse
import hashlib
import json
from pathlib import Path

from navigation.forest import ROOT
from navigation.noise_development import run_case
from navigation.takeoff_development import configuration as base_configuration

SPEC = ROOT / "configs/autonomy/covariance_matching_v1.json"


def configuration(case_id):
    spec = json.loads(SPEC.read_text())
    assert (
        hashlib.sha256((ROOT / spec["base_protocol"]).read_bytes()).hexdigest()
        == spec["base_protocol_sha256"]
    )
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, row, protocol, case = base_configuration(task["base_takeoff_task_id"])
    protocol["measurement_noise"]["seed"] = task["seed"]
    protocol["noise_development_task"] = task
    protocol["estimator_noise_matching"] = {
        "enabled": task["matching_enabled"],
        "model": spec["protocol_id"],
        "protocol_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    }
    return spec, row, protocol, case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, matching=True)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
