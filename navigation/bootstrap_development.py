"""Opt-in bounded-pose bootstrap: same maps, noise, estimator and safety gates."""

import argparse
import copy
import hashlib
import json
from pathlib import Path

from navigation.forest import ROOT
from navigation.noise_development import configuration as noise_configuration
from navigation.noise_development import run_case

SPEC = ROOT / "configs/autonomy/bootstrap_noise_v1.json"


def configuration(case_id):
    spec = json.loads(SPEC.read_text())
    if (
        hashlib.sha256((ROOT / spec["base_noise_protocol"]).read_bytes()).hexdigest()
        != spec["base_noise_sha256"]
    ):
        raise ValueError("Original noise protocol changed")
    task = next((t for t in spec["tasks"] if t["id"] == case_id), None)
    if task is None:
        raise ValueError("Unknown bootstrap development task")
    _, row, protocol, case = noise_configuration(task["base_task_id"])
    protocol = copy.deepcopy(protocol)
    protocol["navigation"]["bootstrap_model"] = spec["bootstrap_model"]
    protocol["measurement_noise"]["seed"] = task["seed"]
    protocol["noise_development_task"] = task
    protocol["bootstrap_development_protocol_sha256"] = hashlib.sha256(
        SPEC.read_bytes()
    ).hexdigest()
    return spec, row, protocol, case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, bootstrap=True)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
