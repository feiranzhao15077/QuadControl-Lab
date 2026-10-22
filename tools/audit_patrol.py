"""Independent ordered-target, dwell and cumulative-route audit of recorded patrols."""

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from tools.audit_mission import audit as mission_audit


def physical_dwell_windows(folder, windows, settings):
    # samples.csv contains every committed physics interval. trajectory.csv is
    # a 50 Hz display export and must never stand in for this physical record.
    with (folder / "samples.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            for w in windows:
                if w["start_s"] - 1e-9 <= t <= w["end_s"] + 1e-9:
                    error = float(
                        np.linalg.norm(
                            np.array([float(row[key]) for key in ("px", "py", "pz")]) - w["target"]
                        )
                    )
                    speed = float(np.linalg.norm([float(row[key]) for key in ("vx", "vy", "vz")]))
                    w["physical_samples"] += 1
                    w["maximum_physical_error_m"] = max(w["maximum_physical_error_m"], error)
                    w["maximum_physical_speed_mps"] = max(w["maximum_physical_speed_mps"], speed)
    assert all(w["physical_samples"] >= 3001 for w in windows)
    assert all(w["maximum_physical_error_m"] <= settings["position_tolerance_m"] for w in windows)
    assert all(w["maximum_physical_speed_mps"] <= settings["speed_tolerance_mps"] for w in windows)


def audit(path):
    path = Path(path)
    prior = path.with_name("patrol-audit.json")
    if prior.exists():
        result = json.loads(prior.read_text())
        assert result["source_manifest_sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
        return result
    inherited = mission_audit(path)
    m = json.loads(path.read_text())
    p = m["mission_protocol"]
    settings = p["patrol"]
    events = [json.loads(line) for line in path.with_name("events.jsonl").read_text().splitlines()]
    completions = [e for e in events if e["kind"] == "patrol_target_completed"]
    samples = [e for e in events if e["kind"] == "patrol_dwell_sample"]
    plans = [e for e in events if e["kind"] == "certified_local_plan"]
    expected = settings["targets"]
    assert len(completions) == len(expected) == 4
    assert [e["target_id"] for e in completions] == [t["id"] for t in expected]
    assert m["status"] == "COMPLETED" and m["completed_landing"]
    assert m["duration_s"] <= p["navigation"]["maximum_duration_s"]
    source = m["observation_source"]
    windows = []
    previous = 0.0
    for index, (completed, target) in enumerate(zip(completions, expected, strict=True)):
        assert completed["target_index"] == index and completed["source"] == source
        assert completed["target_kind"] == target["kind"]
        assert completed["target_enu_m"] == target["position_enu_m"]
        start, end = completed["dwell_start_s"], completed["time_s"]
        assert start >= previous and end - start >= settings["dwell_s"] - 1e-9
        rows = [
            s
            for s in samples
            if s["target_index"] == index and start - 1e-9 <= s["time_s"] <= end + 1e-9
        ]
        assert (
            len(rows) >= 301
            and abs(rows[0]["time_s"] - start) < 1e-9
            and abs(rows[-1]["time_s"] - end) < 1e-9
        )
        times = np.array([r["time_s"] for r in rows])
        assert np.allclose(np.diff(times), 0.01, atol=1e-9, rtol=0)
        assert all(r["source"] == source for r in rows)
        errors = np.linalg.norm(
            np.array([r["position_used_enu_m"] for r in rows]) - target["position_enu_m"], axis=1
        )
        speeds = np.linalg.norm([r["velocity_used_enu_mps"] for r in rows], axis=1)
        assert max(errors) <= settings["position_tolerance_m"]
        assert max(speeds) <= settings["speed_tolerance_mps"]
        leg_plans = [e for e in plans if previous - 1e-9 <= e["time_s"] < start]
        assert leg_plans
        assert np.array_equal(leg_plans[-1]["target_enu_m"], target["position_enu_m"])
        assert all(np.array_equal(e["route"][-1], target["position_enu_m"]) for e in leg_plans)
        windows.append(
            {
                "target_id": target["id"],
                "start_s": start,
                "end_s": end,
                "accepted_observation_samples": len(rows),
                "maximum_observation_error_m": float(max(errors)),
                "maximum_observation_speed_mps": float(max(speeds)),
                "physical_samples": 0,
                "maximum_physical_error_m": 0.0,
                "maximum_physical_speed_mps": 0.0,
                "target": target["position_enu_m"],
            }
        )
        previous = end
    assert (
        hashlib.sha256(path.with_name("samples.csv").read_bytes()).hexdigest()
        == m["samples_sha256"]
    )
    physical_dwell_windows(path.parent, windows, settings)
    corridors = m["observed_navigation"]["mission"]["vertical_corridors"]
    assert [c["phase"] for c in corridors] == ["TAKEOFF", "LAND"]
    assert corridors[-1]["time_s"] >= completions[-1]["time_s"]
    assert np.array_equal(corridors[-1]["start_enu_m"], expected[-1]["position_enu_m"])
    assert np.array_equal(
        expected[-1]["position_enu_m"][:2], m["scenario"]["initial_position_m"][:2]
    )
    length = sum(
        float(np.linalg.norm(np.array(e["target_enu_m"]) - e["start_enu_m"])) for e in plans
    )
    nav = m["observed_navigation"]
    assert abs(length - nav["executed_reference_length_m"]) < 1e-9
    assert length <= p["navigation"]["maximum_executed_path_m"] and len(plans) == nav["local_plans"]
    assert nav["mission"]["patrol"]["completed_targets"] == completions
    result = {
        "status": "PASS",
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "inherited_audit": inherited,
        "dwell_windows": windows,
        "physical_sample_source": "samples.csv / every committed 1 ms state",
        "physical_samples_sha256": m["samples_sha256"],
        "cumulative_reference_length_m": length,
        "local_plans": len(plans),
        "target_order": [e["target_id"] for e in completions],
        "landing_after_home_dwell": True,
    }
    with prior.open("x") as f:
        json.dump(result, f, indent=2)
    return result
