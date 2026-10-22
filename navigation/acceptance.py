"""Frozen held-out tasks: no controller, estimator, map or planner tuning."""

import argparse
import copy
import hashlib
import json
import random
import traceback
import uuid
from pathlib import Path

from navigation.forest import ROOT, canonical
from navigation.full_mission import FullMission
from navigation.full_mission import configuration as mission_configuration
from navigation.known_map import prepare

SPEC = ROOT / "configs/autonomy/phase7_acceptance.json"
GROUPS = ("known_truth", "known_estimated", "observed_truth", "observed_estimated")
FAMILIES = ("single_post", "wide_passage", "occluded_pair", "irregular_cluster", "opposing_turns")


def generate_case(group, index, master_seed):
    seed = master_seed + GROUPS.index(group) * 1000 + index
    rng = random.Random(seed)
    family = FAMILIES[(index - 1) // 4]
    rotation = rng.randrange(4)
    tx, ty = rng.choice((-1.0, -0.5, 0.0, 0.5, 1.0)), rng.choice((-1.0, -0.5, 0.0, 0.5, 1.0))

    def point(p):
        x, y, z = p
        for _ in range(rotation):
            x, y = -y, x
        return [round(x + tx, 4), round(y + ty, 4), z]

    span = 4.0 if family == "opposing_turns" else 3.0
    if family == "single_post":
        centers = [(rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15))]
        witness = [(-span, 0, 2.5), (-span, -2.5, 2.5), (span, -2.5, 2.5), (span, 0, 2.5)]
    elif family == "wide_passage":
        centers = [(0.0, -2.8), (0.1, 2.8)]
        witness = [(-span, 0, 2.5), (span, 0, 2.5)]
    elif family == "occluded_pair":
        centers = [(-0.8, 0.0), (0.85, 0.1)]
        witness = [(-span, 0, 2.5), (-span, -2.5, 2.5), (span, -2.5, 2.5), (span, 0, 2.5)]
    elif family == "irregular_cluster":
        centers = [(-0.5, -0.2), (0.3, 0.4), (0.8, -0.4), (-0.6, 0.5)]
        witness = [(-span, 0, 2.5), (-span, -3.0, 2.5), (span, -3.0, 2.5), (span, 0, 2.5)]
    else:
        centers = [(-1.3, -1.0), (1.3, 1.0)]
        witness = [(-span, 0, 2.5), (-span, 3.5, 2.5), (span, 3.5, 2.5), (span, 0, 2.5)]
    boxes = []
    for i, (x, y) in enumerate(centers):
        if family != "single_post":
            x += rng.uniform(-0.06, 0.06)
            y += rng.uniform(-0.06, 0.06)
        wx = rng.uniform(0.16, 0.25)
        wy = rng.uniform(0.48, 0.6) if family == "wide_passage" else rng.uniform(0.16, 0.25)
        a, b = (
            point((x - wx, y - wy, 0.0)),
            point((x + wx, y + wy, round(rng.uniform(5.5, 5.8), 4))),
        )
        boxes.append(
            {
                "id": f"obstacle-{i + 1:02d}",
                "min_enu_m": [min(a[k], b[k]) for k in range(3)],
                "max_enu_m": [max(a[k], b[k]) for k in range(3)],
            }
        )
    return {
        "id": f"p7_{group}_{index:02d}",
        "group": group,
        "index": index,
        "seed": seed,
        "family": family,
        "map_mode": "KNOWN" if group.startswith("known") else "OBSERVED",
        "feedback_source": "ESTIMATED" if group.endswith("estimated") else "IDEAL_BENCHMARK",
        "rotation_quarter_turns": rotation,
        "translation_xy_m": [tx, ty],
        "start_m": point((-span, 0.0, 2.5)),
        "goal_m": point((span, 0.0, 2.5)),
        "obstacles": boxes,
        "takeoff_land": True,
        "geometry_witness_enu_m": [point(p) for p in witness],
        "witness_access": "STATIC_REACHABILITY_AUDIT_ONLY_NEVER_SENT_TO_NAVIGATOR",
    }


def generate_catalog(master_seed=2026102107):
    dependency = SPEC.with_name("phase6_mission.json")
    return {
        "protocol_id": "autonomy-phase7-independent-v1",
        "frozen_before_physical_runs": "2026-10-21",
        "master_seed": master_seed,
        "base_mission_protocol_sha256": hashlib.sha256(dependency.read_bytes()).hexdigest(),
        "groups": list(GROUPS),
        "tasks_per_group": 20,
        "primary_task_count": 80,
        "families": list(FAMILIES),
        "cases": [generate_case(g, i, master_seed) for g in GROUPS for i in range(1, 21)],
        "execution": {
            "maximum_workers": 4,
            "child_timeout_s": 3600,
            "minimum_free_disk_bytes": 3 * 1024**3,
        },
        "acceptance": {
            "required_completed_per_group": 20,
            "required_success_fraction": 1.0,
            "maximum_collisions": 0,
            "maximum_clearance_violations": 0,
            "truth_fallback_count": 0,
            "maximum_task_time_s": 450.0,
            "maximum_executed_navigation_reference_m": 20.0,
            "minimum_surface_clearance_m": 0.25,
            "maximum_tracking_error_m": 0.1,
            "maximum_speed_mps": 0.25,
            "maximum_planning_wall_s": 2.0,
        },
        "repeat_case_ids": [f"p7_{g}_01" for g in GROUPS],
        "unity_video_case_ids": ["p7_known_estimated_01", "p7_observed_estimated_01"],
        "selection_policy": (
            "ALL_80_FROZEN_TASKS_COUNT; NO_POST_OUTCOME_REPLACEMENT_OR_THRESHOLD_CHANGE"
        ),
        "scope": (
            "New stratified static-box tasks, full takeoff/navigation/landing, ideal aided "
            "localization and ideal support-plane-filtered depth. No noisy GPS, moving "
            "obstacles, photographic inspection or real flight claim."
        ),
    }


def configuration(case_id):
    catalog = json.loads(SPEC.read_text())
    if (
        hashlib.sha256(SPEC.with_name("phase6_mission.json").read_bytes()).hexdigest()
        != catalog["base_mission_protocol_sha256"]
    ):
        raise ValueError("Acceptance base protocol changed")
    row = next((r for r in catalog["cases"] if r["id"] == case_id), None)
    if row is None:
        raise ValueError("Unknown frozen acceptance identity")
    protocol = copy.deepcopy(mission_configuration())
    protocol.update(
        protocol_id=catalog["protocol_id"],
        frozen_before_first_experiment=catalog["frozen_before_physical_runs"],
        acceptance_catalog_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        acceptance_group=row["group"],
        acceptance_case_sha256=hashlib.sha256(canonical(row).encode()).hexdigest(),
    )
    case = {
        k: copy.deepcopy(row[k]) for k in ("id", "start_m", "goal_m", "obstacles", "takeoff_land")
    }
    protocol["reachable"] = [case]
    if row["map_mode"] == "KNOWN":
        protocol["hold_s"] = 6.0
    return catalog, row, protocol, case


def run_case(case_id, output_root, *, catalog_version="v1"):
    from navigation.benchmark import run_scenario
    from visualization.journal import source_snapshot

    if catalog_version == "v2":
        from navigation.acceptance_v2 import SPEC as selected_spec
        from navigation.acceptance_v2 import configuration as selected_configuration
    elif catalog_version == "v1":
        selected_spec, selected_configuration = SPEC, configuration
    else:
        raise ValueError("Unknown acceptance catalog version")
    _catalog, row, protocol, case = selected_configuration(case_id)
    folder = output_root / ("case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    record = {
        "status": "RUNNING",
        "case": row,
        "case_sha256": hashlib.sha256(canonical(row).encode()).hexdigest(),
        "catalog_sha256": hashlib.sha256(selected_spec.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, folder / "source.zip"),
        "physical_manifest": None,
    }

    def save():
        (folder / "case-manifest.json").write_text(json.dumps(record, indent=2))

    save()
    try:
        estimated = row["feedback_source"] == "ESTIMATED"
        if row["map_mode"] == "KNOWN":
            mission = prepare(case, protocol)
        else:
            base = json.loads(SPEC.with_name("phase2_truth_navigation.json").read_text())
            mission = FullMission(case, protocol, estimated, base)
        result = run_scenario(
            case_id, estimated=estimated, mission=mission, output_root=folder / "flight"
        )
        record.update(
            status=result["status"], reason=result["reason"], physical_manifest=result["manifest"]
        )
    except BaseException as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2)
        )
        paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
        if paths:
            m = json.loads(paths[0].read_text())
            record.update(status=m["status"], reason=m["reason"], physical_manifest=str(paths[0]))
        else:
            record.update(status="FAILED", reason=repr(error))
    finally:
        save()
    result = {
        "case_id": case_id,
        "group": row["group"],
        "seed": row["seed"],
        "status": record["status"],
        "reason": record.get("reason", ""),
        "case_manifest": str(folder / "case-manifest.json"),
        "physical_manifest": record["physical_manifest"],
        "catalog_sha256": record["catalog_sha256"],
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run_case(args.case, args.output_root)["status"] != "COMPLETED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
