"""New held-out catalog for the frozen certificate/scan V2 model."""

import argparse
import copy
import hashlib
import json
from pathlib import Path

from navigation.acceptance import generate_catalog as original_catalog
from navigation.forest import ROOT, canonical
from navigation.full_mission import configuration as mission_configuration

SPEC = ROOT / "configs/autonomy/phase7_acceptance_v2.json"
MODEL_SPEC = ROOT / "configs/autonomy/phase7_certificate_development.json"
MASTER_SEED = 202610211107


def generate_catalog():
    catalog = original_catalog(MASTER_SEED)
    catalog["protocol_id"] = "autonomy-phase7-independent-v2"
    for row in catalog["cases"]:
        row["id"] = row["id"].replace("p7_", "p7v2_", 1)
    for key in ("repeat_case_ids", "unity_video_case_ids"):
        catalog[key] = [name.replace("p7_", "p7v2_", 1) for name in catalog[key]]
    catalog["certificate_model_spec_sha256"] = hashlib.sha256(MODEL_SPEC.read_bytes()).hexdigest()
    catalog["scope"] += (
        " V2 explicitly assumes an ideal six-direction head with pixel-grid roll scan "
        "0/22.5/45/67.5 degrees. Same range, resolution, FOV, cadence and pose budgets. "
        "Frozen V1 and V2 development maps are excluded. No unseen-family claim."
    )
    return catalog


def configuration(case_id):
    catalog = json.loads(SPEC.read_text())
    if (
        hashlib.sha256(MODEL_SPEC.read_bytes()).hexdigest()
        != catalog["certificate_model_spec_sha256"]
    ):
        raise ValueError("Frozen V2 certificate model spec changed")
    if (
        hashlib.sha256(SPEC.with_name("phase6_mission.json").read_bytes()).hexdigest()
        != catalog["base_mission_protocol_sha256"]
    ):
        raise ValueError("V2 base mission protocol changed")
    row = next((r for r in catalog["cases"] if r["id"] == case_id), None)
    if row is None:
        raise ValueError("Unknown frozen V2 acceptance identity")
    model = json.loads(MODEL_SPEC.read_text())
    protocol = copy.deepcopy(mission_configuration())
    protocol["navigation"].update(model["navigation_overrides"])
    protocol["sensor"].update(model["sensor_scan_overrides"])
    protocol.update(
        protocol_id=catalog["protocol_id"],
        frozen_before_first_experiment=catalog["frozen_before_physical_runs"],
        acceptance_catalog_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        acceptance_group=row["group"],
        acceptance_case_sha256=hashlib.sha256(canonical(row).encode()).hexdigest(),
        certificate_model_spec_sha256=catalog["certificate_model_spec_sha256"],
    )
    case = {
        k: copy.deepcopy(row[k]) for k in ("id", "start_m", "goal_m", "obstacles", "takeoff_land")
    }
    protocol["reachable"] = [case]
    if row["map_mode"] == "KNOWN":
        protocol["hold_s"] = 6.0
    return catalog, row, protocol, case


def main():
    from navigation.acceptance import run_case

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, catalog_version="v2")["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
