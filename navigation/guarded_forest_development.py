"""Frozen forest tree solids composed with the already validated guarded estimator."""

import argparse
import hashlib
import json
from pathlib import Path

from navigation.forest import ROOT, ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_covariance_development import configuration as guarded_configuration
from navigation.noise_development import run_case

SPEC = ROOT / "configs/autonomy/guarded_forest_v1.json"
SPEC_LEVEL2 = ROOT / "configs/autonomy/guarded_forest_l2_v1.json"
SPEC_SPEED = ROOT / "configs/autonomy/guarded_forest_speed_v1.json"
SPEC_TRANSPORT = ROOT / "configs/autonomy/position_transport_v1.json"
SPEC_DELAYED = ROOT / "configs/autonomy/delayed_position_v1.json"


def specification_path(case_id):
    if case_id.startswith("forest_l2_delayed_"):
        return SPEC_DELAYED
    if case_id.startswith("forest_l2_transport_"):
        return SPEC_TRANSPORT
    if case_id.startswith("forest_l2_speed_"):
        return SPEC_SPEED
    return SPEC_LEVEL2 if case_id.startswith("forest_l2_") else SPEC


def configuration(case_id):
    selected_spec = specification_path(case_id)
    spec = json.loads(selected_spec.read_text())
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Frozen guarded forest dependency changed: {name}")
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, _, protocol, _ = guarded_configuration(task["base_guarded_task_id"])
    forest, original, case = forest_configuration(spec["level"])
    for key in ("world_min_enu_m", "world_max_enu_m", "body_envelope_radius_m",
                "minimum_surface_clearance_m", "tracking_budget_m", "braking_reserve_m"):
        if protocol[key] != original[key]:
            raise ValueError(f"Guarded and forest physical constraints differ: {key}")
    assert protocol["measurement_noise"]["seed"] == task["seed"]
    protocol.update(
        protocol_id=spec["protocol_id"],
        forest_spec_sha256=hashlib.sha256(
            (ROOT / f"configs/autonomy/forest_level{spec['level']}.json").read_bytes()
        ).hexdigest(),
        reachable=[case],
        noise_development_task=task,
        guarded_forest={"protocol_sha256": hashlib.sha256(selected_spec.read_bytes()).hexdigest(),
                        "geometry_sha256": forest["geometry_sha256"], "level": spec["level"]},
    )
    row = {"id": case["id"], "group": f"forest_l{spec['level']}_guarded_estimated",
           "map_mode": "OBSERVED", "feedback_source": "ESTIMATED"}
    if selected_spec == SPEC_SPEED:
        speed = task["reference_speed_mps"]
        if speed not in spec["speed_stages_mps"] or not 0.15 < speed < 0.25:
            raise ValueError("Speed is outside the frozen development ladder")
        protocol["reference_limit_overrides"]["speed_mps"] = speed
        protocol["forest_speed_experiment"] = {
            "reference_speed_mps": speed,
            "baseline_reference_speed_mps": spec["baseline_reference_speed_mps"],
            "baseline_summary_sha256": spec["dependencies"][spec["baseline_summary"]],
        }
        row["group"] = "forest_l2_guarded_speed_estimated"
    if selected_spec in (SPEC_TRANSPORT, SPEC_DELAYED):
        protocol["reference_limit_overrides"]["speed_mps"] = spec["reference_speed_mps"]
        protocol["position_transport"] = task["transport"]
        protocol["position_transport_experiment"] = {
            "baseline_case_id": task["baseline_case_id"],
            "baseline_summary_sha256": spec["dependencies"][spec["baseline_summary"]],
        }
        row["group"] = "forest_l2_guarded_position_transport"
    if selected_spec == SPEC_DELAYED:
        protocol["delayed_position_fusion"] = dict(spec["delayed_position_fusion"])
        row["group"] = "forest_l2_bounded_delayed_position"
    return spec, row, protocol, case


def make_mission(protocol, case):
    spec, _, expected_case = forest_configuration(protocol["guarded_forest"]["level"])
    assert case == expected_case
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    return ForestMission(spec, protocol, case, True, base)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root, forest=True)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
