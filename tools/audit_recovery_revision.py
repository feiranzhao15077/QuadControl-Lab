"""Audit corrected recovery from raw evidence; development regression only."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts import ObservationProviderStatus
from navigation.mission import StopSegment
from navigation.recovery_revision import EuclideanObservedMap, configuration, specification_path
from navigation.reference import Segment
from tools.audit_position_recovery import read_samples
from tools.audit_recovery_landing import audit as landing_audit


def audit(path, baseline_root=None, *, configure=configuration, protocol_path=specification_path):
    path = Path(path)
    m = json.loads(path.read_text())
    p = m["mission_protocol"]
    spec, task, expected, case, _ = configure(p["recovery_landing_task"]["id"])
    assert p == expected
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert m["scenario"]["initial_position_m"] == case["start_m"]
    world = json.loads((path.parent / "audit-world.json").read_text())
    keys = ("id", "min_enu_m", "max_enu_m")
    assert [{k: b[k] for k in keys} for b in world["obstacles"]] == [
        {k: b[k] for k in keys} for b in case["obstacles"]
    ]
    result = landing_audit(
        path, map_type=EuclideanObservedMap, allow_primary_scan=task["switch_context"] == "LAND"
    )
    mission = m["observed_navigation"]["mission"]
    failure = mission["fault"]
    events = [json.loads(s) for s in (path.parent / "events.jsonl").read_text().splitlines()]
    switches = [e for e in events if e["kind"] == "position_failover"]
    assert len(switches) == 1
    switch = switches[0]["time_s"]
    assert task["primary_dropout_start_s"] < switch <= task["primary_dropout_start_s"] + 0.16
    assert any(e["to"] == "NAVIGATE" and e["time_s"] < switch for e in mission["transitions"])
    secondary = [e for e in events if e["kind"] == "position_failover_during_recovery"]
    if task["switch_context"] == "NORMAL_FLIGHT":
        assert not secondary and failure["reason"] == "PRIMARY_POSITION_TIMEOUT_BACKUP_STOP"
    else:
        assert len(secondary) == 1 and secondary[0]["state"] == task["switch_context"]
        assert failure["reason"] == "SIMULATED_PRIOR_RECOVERY_FAULT"
        assert failure["time_s"] == task["prior_recovery_start_s"]
        assert secondary[0]["reference_action"] == "CONTINUE_EXISTING_CERTIFIED_RECOVERY"
        assert failure["position_failover"] == switches[0]
    original = Segment(
        **{
            **failure["original_reference_segment"],
            "start_m": np.array(failure["original_reference_segment"]["start_m"]),
            "end_m": np.array(failure["original_reference_segment"]["end_m"]),
        }
    )
    t = failure["time_s"]
    stop = StopSegment(
        t, failure["stop_duration_s"], np.array(failure["stop_control_points_enu_m"])
    )
    assert 0 < stop.duration_s <= 2.0
    if failure["stop_curve_policy"] == "CERTIFIED_ORIGINAL_DECELERATION_TAIL":
        assert abs(stop.end_s - original.end_s) < 1e-10
        for now in np.linspace(t, stop.end_s, 21):
            a, b = stop.evaluate(now), original.evaluate(now)
            for name in (
                "position_ref_world_m",
                "velocity_ref_world_mps",
                "acceleration_ref_world_mps2",
            ):
                np.testing.assert_allclose(getattr(a, name), getattr(b, name), rtol=0, atol=1e-10)
    else:
        assert failure["stop_curve_policy"] == "ORIGINAL_TWO_SECOND_STOP"
    estimates = [json.loads(s) for s in (path.parent / "estimation.jsonl").read_text().splitlines()]
    measured_error = max(
        float(np.linalg.norm(np.array(r["estimate_state"][:3]) - r["truth_state_audit_only"][:3]))
        for r in estimates
    )
    assert measured_error <= spec["acceptance"]["maximum_position_estimate_error_m"]
    if task["expectation"] != "BACKUP_LOSS_REFUSAL_DURING_LAND":
        assert (
            m["position_recovery_report"]["backup_status"] == ObservationProviderStatus.READY.value
        )
    compared = 0
    if task.get("baseline_case"):
        baseline_root = Path(baseline_root)
        index = json.loads((baseline_root / "manifest.json").read_text())
        prior = next(r for r in index["results"] if r["case_id"] == task["baseline_case"])
        old = read_samples(Path(prior["flight_manifest"]).parent / "samples.csv")
        values = read_samples(path.parent / "samples.csv")
        compared = round(spec["acceptance"]["prefix_comparison_s"] / m["dt_physics_s"])
        assert len(old) >= compared and len(values) >= compared
        assert np.array_equal(values[:compared], old[:compared])
    result.update(
        stop_curve_policy=failure["stop_curve_policy"],
        stop_duration_s=stop.duration_s,
        switch_context=task["switch_context"],
        switch_time_s=switch,
        independently_measured_position_error_m=measured_error,
        prefix_intervals_compared=compared,
        prefix_identical=True if compared else None,
        protocol_sha256=hashlib.sha256(protocol_path(task["id"]).read_bytes()).hexdigest(),
        scope=spec["scope"],
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--baseline-root", type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.manifest, args.baseline_root)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
