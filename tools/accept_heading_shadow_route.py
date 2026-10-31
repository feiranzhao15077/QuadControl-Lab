"""Frozen longer preplanned route with main-delivered position-loss checks."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT
from navigation.heading_calibration_design import geometry_bound
from navigation.heading_shadow import REBUILD_POSITION_MODEL
from navigation.recovery_independent import configuration
from navigation.world import World
from tools.accept_heading_bias_failure import records, run_case
from tools.accept_heading_position_holdout import inputs, run
from tools.accept_heading_position_physical import monitor_checks
from tools.accept_heading_shadow import audit_reference
from tools.heading_shadow_route_support import RouteMission, RoutePlan

SPEC = ROOT / "configs/autonomy/heading_shadow_route_v1.json"


def preflight(spec):
    _, _, inherited, _, _ = configuration("independent_1_38")
    tasks = {t["id"]: t for t in spec["tasks"]}
    if len(tasks) != len(spec["tasks"]) or len(tasks) != spec["expected_physical_attempts"]:
        raise ValueError("Wrong number of attempts")
    result = {}
    for task in spec["tasks"]:
        effective, case = inputs(spec, task)
        plan = RoutePlan(case["start_m"], effective["physical_design"])
        result[task["id"]] = geometry_bound(plan, World(case, inherited))
        distance = sum(np.linalg.norm(s.end_m - s.start_m) for s in plan.segments)
        if (
            not result[task["id"]]["known_map_envelope_free"]
            or abs(plan.time - 134.5) > 1e-9
            or abs(distance - 10.5) > 1e-9
        ):
            raise ValueError("Frozen turning route does not match design")
        if "paired_baseline" in task:
            base = tasks[task["paired_baseline"]]
            for key in (
                "scene_id",
                "noise_seed",
                "heading_seed",
                "position_transport",
                "heading_source",
                "bound_epoch",
                "refusal_s",
            ):
                if task.get(key) != base.get(key):
                    raise ValueError("Paired physical input differs: " + key)
    return result


def execute(task, spec, certificate, folder):
    effective, case = inputs(spec, task)
    return run_case(
        task,
        effective,
        certificate,
        folder,
        physical_case=case,
        reference_factory=RoutePlan,
        mission_factory=RouteMission,
    )


def input_checks(manifest, spec, task):
    _, case = inputs(spec, task)
    _, _, inherited, _, _ = configuration("independent_1_38")
    plan = RoutePlan(case["start_m"], spec["physical_design"])
    _, h = World(case, inherited).payload(plan.route_points)
    p = manifest["estimated_protocol"]
    return {
        "declared_route_world_payload": manifest["world_sha256"] == h,
        "declared_measurement_seed": p["measurement_noise"]["seed"] == task["noise_seed"],
        "declared_heading_seed": p["heading_perturbation"]["seed"] == task["heading_seed"],
        "declared_position_transport": p["position_transport"] == task["position_transport"],
        "declared_reference_seed": "heading_shadow" not in task
        or p["heading_shadow"]["sensor"]["seed"] == task["heading_shadow"]["sensor"]["seed"],
    }


def audit(row, task):
    checks = {
        "original_physical_and_covariance_gates": row["status"]
        == "PREFIX_PASS_PENDING_REFUSAL_AUDIT"
    }
    if "physical_manifest" not in row:
        row.update(checks=checks, status="CASE_FAIL")
        return
    folder = Path(row["physical_manifest"]).parent
    manifest = json.loads((folder / "manifest.json").read_text())
    checks["expected_primary_outcome"] = (
        manifest["status"] == task["expected_main_status"]
        and row["terminal"]["estimator_status"] == task["expected_terminal_status"]
    )
    checks["formal_plant_estimated_control_only"] = manifest[
        "physical_state_authority"
    ] == "FORMAL_PYTHON_PLANT" and set(manifest["accepted_controller_sources"]) == {"ESTIMATED"}
    transport = records(folder / "position-transport.jsonl")
    drops = [r["time_s"] for r in transport if r["dropped"]]
    checks["declared_first_missing_delivery"] = (
        not drops
        if task["position_transport"]["mode"] == "PASSTHROUGH"
        else bool(drops) and drops[0] == 62.0
    )
    if "heading_shadow" in task:
        events = records(folder / "heading-shadow.jsonl")
        refs = records(folder / "heading-reference.jsonl")
        report = manifest["heading_shadow_report"]
        log = manifest["heading_shadow_logging_report"]
        row.update(monitor_events=events, monitor_report=report, logging_report=log)
        checks.update(monitor_checks(events, report, log, task, len(refs)))
        checks["main_delivered_position_input"] = (
            report["position_input_stage"] == "MAIN_DELIVERED_POSITION_AFTER_TRANSPORT"
        )
        expired = sorted(
            e["metadata"]["window_end_s"] for e in events if e.get("event") == "CONCLUSION_EXPIRED"
        )
        checks["exact_declared_expiry_windows"] = expired == task["required_expired_ends_s"]
        reference_audit = audit_reference(
            folder,
            task["heading_shadow"]["sensor"],
            observation_horizon_s=task.get("refusal_s"),
        )
        row["reference_audit"] = reference_audit
        checks["independent_reference_reconstructed"] = reference_audit["passed"]
        if task["position_transport"]["mode"] == "BURST_DROP":
            checks["loss_seen_before_next_window"] = (
                report["last_failure"]["time_s"] == drops[0] == 62.0
            )
            if task["expected_main_status"] == "COMPLETED":
                delivered = [
                    r["time_s"]
                    for r in transport
                    if r["time_s"] > 62 and r["delivered"] is not None
                ]
                checks["position_returns_as_declared"] = (
                    drops == [62.0] and abs(delivered[0] - 62.05) < 1e-9
                )
                if not (
                    task.get("expected_rebuild")
                    and task["heading_shadow"]["monitor"]["model"] == REBUILD_POSITION_MODEL
                ):
                    checks["position_returns_but_shadow_stays_latched"] = (
                        report["latched"]
                        and report["last_sim_status"] == "UNAVAILABLE_POSITION_AID"
                    )
    else:
        checks["unrequested_service_absent"] = "heading_shadow_report" not in manifest
    if task["expected_main_status"] == "FAILED":
        rejected = [e for e in records(folder / "events.jsonl") if e["kind"] == "sensor_rejected"]
        controls = records(folder / "controls.jsonl")
        estimates = records(folder / "estimation.jsonl")
        with (folder / "samples.csv").open() as f:
            samples = list(csv.DictReader(f))
        when = task["refusal_s"]
        checks["primary_stale_guard_no_physics_or_control_after_refusal"] = (
            len(rejected) == 1
            and abs(rejected[0]["time_s"] - when) < 1e-9
            and "stale" in rejected[0]["reason"].lower()
            and abs(float(samples[-1]["sim_time_s"]) - when) < 1e-9
            and max(c["time_s"] for c in controls) < when
            and max(e["time_s"] for e in estimates) < when
        )
        checks["numeric_refusal_not_landing_or_recovery"] = (
            not manifest["completed_landing"]
            and manifest["disarmed_at_s"] is None
            and not any(e["kind"] == "position_failover" for e in records(folder / "events.jsonl"))
        )
    row["physical_audit"]["scope"] = "AIRBORNE_PREPLANNED_KNOWN_MAP_TURNING_ROUTE"
    row.update(checks=checks, status="CASE_PASS" if all(checks.values()) else "CASE_FAIL")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(
        parser.parse_args().output_root,
        spec_path=SPEC,
        preflight_fn=preflight,
        execute_fn=execute,
        audit_fn=audit,
        input_checks_fn=input_checks,
    )
