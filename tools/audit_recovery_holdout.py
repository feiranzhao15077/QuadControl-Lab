"""Independently verify frozen scene provenance and existing landing evidence."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts import ObservationProviderStatus
from navigation.forest import canonical
from navigation.recovery_holdout import SPEC, configuration
from tools.audit_recovery_landing import audit as landing_audit


def audit(path):
    path = Path(path)
    manifest = json.loads(path.read_text(encoding="utf-8"))
    p = manifest["mission_protocol"]
    spec, task, expected, case, forest = configuration(p["recovery_landing_task"]["id"])
    assert p == expected
    assert manifest["scenario"]["initial_position_m"] == case["start_m"]
    assert manifest["physical_state_authority"] == spec["physical_state_authority"]
    world = json.loads((path.parent / "audit-world.json").read_text(encoding="utf-8"))
    assert [
        {k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in world["obstacles"]
    ] == [{k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in case["obstacles"]]
    result = landing_audit(path)
    report = manifest["position_recovery_report"]
    events = [json.loads(s) for s in (path.parent / "events.jsonl").read_text().splitlines()]
    switches = [e for e in events if e["kind"] == "position_failover"]
    assert len(switches) == 1
    switch = switches[0]["time_s"]
    assert task["primary_dropout_start_s"] < switch <= task["primary_dropout_start_s"] + 0.16
    mission = manifest["observed_navigation"]["mission"]
    assert any(e["to"] == "NAVIGATE" and e["time_s"] < switch for e in mission["transitions"])
    assert report["backup_status"] == ObservationProviderStatus.READY.value
    estimates = [json.loads(s) for s in (path.parent / "estimation.jsonl").read_text().splitlines()]
    max_error = max(
        float(np.linalg.norm(np.array(r["estimate_state"][:3]) - r["truth_state_audit_only"][:3]))
        for r in estimates
    )
    assert max_error <= spec["acceptance"]["maximum_position_estimate_error_m"]
    result.update(
        scene_id=forest["id"],
        scene_sha256=hashlib.sha256(canonical(forest).encode()).hexdigest(),
        geometry_sha256=forest["geometry_sha256"],
        protocol_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        primary_dropout_start_s=task["primary_dropout_start_s"],
        switch_time_s=switch,
        independently_measured_position_error_m=max_error,
        acceptance_scope=spec["scope"],
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = audit(args.manifest)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
