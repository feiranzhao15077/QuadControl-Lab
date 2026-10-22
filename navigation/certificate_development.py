"""Explicit post-failure development protocol; never independent G7 acceptance."""

import hashlib
import json
from pathlib import Path

from navigation.acceptance import configuration as original_configuration
from navigation.benchmark import run_scenario
from navigation.full_mission import FullMission
from navigation.unknown import ROOT

SPEC = ROOT / "configs/autonomy/phase7_certificate_development.json"


def configuration(case_id):
    catalog, row, protocol, case = original_configuration(case_id)
    spec = json.loads(SPEC.read_text())
    assert protocol["acceptance_catalog_sha256"] == spec["parent_catalog_sha256"]
    assert row["map_mode"] == "OBSERVED"
    protocol["protocol_id"] = spec["protocol_id"]
    protocol["development_scope"] = spec["status"]
    protocol["development_spec_sha256"] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    protocol["navigation"].update(spec["navigation_overrides"])
    protocol["sensor"].update(spec["sensor_scan_overrides"])
    return catalog, row, protocol, case


def run(case_id, output):
    _, row, protocol, case = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    estimated = row["feedback_source"] == "ESTIMATED"
    mission = FullMission(case, protocol, estimated, base)
    return run_scenario(case_id, estimated=estimated, mission=mission, output_root=Path(output))
