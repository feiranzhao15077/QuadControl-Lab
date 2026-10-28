"""Post-campaign review; retain original failures and never rerun physical trials."""

import argparse
import hashlib
import json
import traceback
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT
from navigation.mission import StopSegment
from navigation.online import OnlineReference
from navigation.recovery_holdout import configuration, preflight
from tools.audit_position_recovery import read_samples
from tools.audit_recovery_holdout import audit
from tools.audit_recovery_landing import verify_independent_clearance


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def review(campaign):
    campaign = Path(campaign)
    original = json.loads(campaign.read_text(encoding="utf-8"))
    assert original["status"] == "FAILED" and original["source_unchanged"]
    folder = campaign.parent / ("review-" + uuid.uuid4().hex)
    folder.mkdir(exist_ok=False)
    files = [
        "navigation/recovery_holdout.py",
        "tools/audit_recovery_holdout.py",
        "tools/audit_recovery_landing.py",
        "tools/review_recovery_holdout.py",
        "tools/accept_recovery_holdout.py",
        "tests/unit/test_recovery_holdout.py",
    ]
    digests = {name: sha(ROOT / name) for name in files}
    with zipfile.ZipFile(folder / "review-source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in files:
            archive.write(ROOT / name, name)
    rows = []
    for record in sorted(original["results"], key=lambda r: r["case_id"]):
        path = Path(record["flight_manifest"])
        m = json.loads(path.read_text(encoding="utf-8"))
        p = m["mission_protocol"]
        _, _, expected, case, _ = configuration(record["case_id"])
        assert p == expected
        world = json.loads((path.parent / "audit-world.json").read_text())
        keys = ("id", "min_enu_m", "max_enu_m")
        assert [{k: b[k] for k in keys} for b in world["obstacles"]] == [
            {k: b[k] for k in keys} for b in case["obstacles"]
        ]
        values = read_samples(path.parent / "samples.csv")
        assert len(values) == m["sample_count"]
        clearance = verify_independent_clearance(values, m, path.parent)
        mission = m["observed_navigation"]["mission"]
        events = [json.loads(s) for s in (path.parent / "events.jsonl").read_text().splitlines()]
        row = {
            "case_id": record["case_id"],
            "original_audit_status": record["audit_status"],
            "scenario_preflight_errors": preflight(record["case_id"]),
            "physical_status": m["status"],
            "physical_landing": m["completed_landing"],
            "reason": m["reason"],
            "fault": mission["fault"],
            "final": m["mission_physical_final"],
            "sample_count": len(values),
            "state_sha256": m["state_sha256"],
            "flight_manifest_sha256": sha(path),
            "independent_minimum_clearance_m": clearance,
            "maximum_speed_mps": float(np.linalg.norm(values[:, 3:6], axis=1).max()),
            "navigation_began": any(t["to"] == "NAVIGATE" for t in mission["transitions"]),
            "review_audit_status": "FAIL",
        }
        try:
            result = audit(path)
        except Exception as error:
            (folder / (record["case_id"] + "-audit-error.txt")).write_text(
                traceback.format_exc(), encoding="utf-8"
            )
            row["review_audit_error"] = repr(error)
        else:
            target = folder / (record["case_id"] + "-audit.json")
            target.write_text(json.dumps(result, indent=2), encoding="utf-8")
            row.update(review_audit_status="PASS", landing_audit=result, audit_sha256=sha(target))
        if row["scenario_preflight_errors"]:
            row["classification"] = "INVALID_SCENARIO_OFF_LATTICE"
        elif "STOP_OUTSIDE_PRIOR_CERTIFICATE" in m["reason"]:
            row["classification"] = "STOP_ADMISSION_REFUSAL"
            last = [e for e in events if e["kind"] == "certified_local_plan"][-1]
            a, b = np.array(last["start_enu_m"]), np.array(last["target_enu_m"])
            plan = OnlineReference(a, b, p["navigation"], m["protocol"]["reference_limits"])
            plan.commit(last["time_s"], b)
            when = mission["fault"]["time_s"]
            stop = StopSegment.from_reference(
                when, p["mission"]["stop_duration_s"], plan.current.evaluate(when)
            )
            delta = b - a
            parameter = (stop.points - a) @ delta / (delta @ delta)
            assert not stop.inside_certificate(a, b)
            controls = [
                json.loads(s) for s in (path.parent / "controls.jsonl").read_text().splitlines()
            ]
            assert all(c["time_s"] < when for c in controls)
            assert len(values) == round(when / m["dt_physics_s"])
            row["stop_control_point_parameters"] = parameter.tolist()
            row["maximum_control_point_overrun_m"] = float(
                max(0.0, parameter.max() - 1) * np.linalg.norm(delta)
            )
            row["rejected_before_next_control_and_commit"] = True
        elif "Repeated or late recovery event" in m["reason"]:
            row["classification"] = "SECOND_FAULT_DURING_EXISTING_RECOVERY"
            assert mission["fault"]["reason"] == "NO_CERTIFIED_PROGRESS"
            lands = [t for t in mission["transitions"] if t["to"] == "LAND"]
            switches = [e for e in events if e["kind"] == "position_failover"]
            assert len(lands) == len(switches) == 1
            assert lands[0]["time_s"] < switches[0]["time_s"]
            row["prior_landing_start_s"] = lands[0]["time_s"]
            row["primary_switch_s"] = switches[0]["time_s"]
        else:
            assert row["review_audit_status"] == "PASS"
            row["classification"] = "CERTIFIED_EMERGENCY_LANDING"
        rows.append(row)
    by_id = {r["case_id"]: r for r in rows}
    repeat_identical = all(
        by_id[t["id"]]["state_sha256"] == by_id[t["repeat_of"]]["state_sha256"]
        for t in original["tasks"]
        if "repeat_of" in t
    )
    report = {
        "status": "FAILED",
        "original_campaign_status": original["status"],
        "original_campaign_sha256": sha(campaign),
        "physical_trials_repeated": 0,
        "review_source_sha256": digests,
        "review_source_archive_sha256": sha(folder / "review-source.zip"),
        "explanation": (
            "Correct READY enum audit contract; preflight exposes two invalid frozen scenes. "
            "Original campaign/files/results unchanged. Physical failures remain failures; "
            "no scenes, gates or numerical flight logic changed."
        ),
        "evidence_passed": sum(r["review_audit_status"] == "PASS" for r in rows),
        "invalid_scenario_trials": sum(bool(r["scenario_preflight_errors"]) for r in rows),
        "raw_state_repeat_identical": repeat_identical,
        "cases": rows,
    }
    assert all(sha(ROOT / name) == digest for name, digest in digests.items())
    target = folder / "review.json"
    target.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(
        json.dumps(
            {
                "review": str(target),
                "status": report["status"],
                "evidence_passed": report["evidence_passed"],
            }
        ),
        flush=True,
    )
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    review(parser.parse_args().campaign)


if __name__ == "__main__":
    main()
