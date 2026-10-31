"""Frozen explicit fresh-record rebuilding on the established turning route."""

import argparse
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_position_holdout import run
from tools.accept_heading_shadow_route import audit as route_audit
from tools.accept_heading_shadow_route import execute, preflight
from tools.accept_heading_shadow_route import input_checks as route_input_checks

SPEC = ROOT / "configs/autonomy/heading_shadow_rebuild_v1.json"


def input_checks(manifest, spec, task):
    checks = route_input_checks(manifest, spec, task)
    if "heading_shadow" in task:
        checks["declared_explicit_requests"] = manifest["estimated_protocol"]["heading_shadow"].get(
            "rebuild_requests", []
        ) == task["heading_shadow"].get("rebuild_requests", [])
    return checks


def rebuild_checks(events, report, task):
    accepted = [e for e in events if e.get("event") == "RESULT_ACCEPTED"]
    started = [e for e in events if e.get("event") == "REBUILD_STARTED"]
    rejected = [e for e in events if e.get("event") == "REBUILD_REJECTED"]
    validated = [e for e in events if e.get("event") == "REBUILD_VALIDATED"]
    outcome = task["rebuild_outcome"]
    if outcome == "ACCEPT":
        new = [e for e in accepted if e["metadata"]["record_id"] == "REBUILT_1"]
        return {
            "one_explicit_fresh_record": len(started) == 1
            and abs(started[0]["time_s"] - 64.0) < 1e-9
            and started[0]["generation"] == 2
            and started[0]["cleared_samples"] == 4001
            and not rejected,
            "all_new_windows_after_fence": len(new) == 10
            and all(
                e["metadata"]["window_start_s"] >= 64.0 - 1e-9
                and e["metadata"]["window_end_s"] >= 84.0 - 1e-9
                for e in new
            ),
            "no_old_conclusion_during_rebuild": all(
                not e["available"] for e in events if 62.0 <= e["time_s"] < 84.0
            ),
            "fresh_record_validated_only_by_new_fit": len(validated) == 1
            and bool(new)
            and validated[0]["metadata"] == new[0]["metadata"]
            and validated[0]["time_s"] == new[0]["time_s"]
            and report["rebuild_verification"]["metadata"] == new[0]["metadata"],
            "bounded_rebuild_history_and_identity": len(report["rebuild_history"]) == 1
            and report["record_id"] == "REBUILT_1"
            and report["record_origin_s"] == 64.0
            and report["rebuild_rejections"] == 0,
        }
    return {
        "no_unauthorized_new_record": not started
        and not validated
        and not report["rebuild_history"]
        and report["rebuild_verification"] is None
        and report["record_id"] == "INITIAL",
        "expected_request_rejection": len(rejected) == (1 if outcome == "REJECT" else 0)
        and report["rebuild_rejections"] == (1 if outcome == "REJECT" else 0)
        and (
            outcome != "REJECT"
            or (abs(rejected[0]["time_s"] - 62.1) < 1e-9
            and rejected[0]["rejection_reason"] == "COMPLETE_CURRENT_AIDS_REQUIRED")
        ),
        "no_resurrection_without_new_record": report["latched"]
        and not report["last_sim_available"]
        and all(e["time_s"] < 62.0 for e in accepted),
    }


def audit(row, task):
    route_audit(row, task)
    if "heading_shadow" in task and "monitor_events" in row:
        row["checks"].update(rebuild_checks(row["monitor_events"], row["monitor_report"], task))
        row["status"] = "CASE_PASS" if all(row["checks"].values()) else "CASE_FAIL"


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
