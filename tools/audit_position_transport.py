"""Audit transport outcomes separately from complete-flight or landing passes."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from navigation.forest import ROOT
from navigation.guarded_forest_development import configuration
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_noise import audit as noise_audit
from tools.audit_takeoff import audit as startup_audit


def audit(path, case_id):
    path = Path(path)
    m = json.loads(path.read_text())
    spec, _, protocol, _ = configuration(case_id)
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    assert m["known_map_protocol"] == protocol
    result = dict(noise_audit=noise_audit(path, case_id, guarded=True, forest=True),
                  startup_audit=startup_audit(path), bootstrap_audit=bootstrap_audit(path))
    assert result["startup_audit"]["maximum_airborne_acceleration_mps2"] <= 0.5
    assert m["estimation_metrics"]["estimate_position_max_m"] <= 0.05
    assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
    transport = m["position_transport_report"]
    with path.with_name("trajectory.csv").open() as f:
        for row in csv.DictReader(f):
            actual = np.array([float(row[f"position_{a}_world_m"]) for a in "xyz"])
            target = np.array([float(row[f"reference_position_{a}_world_m"]) for a in "xyz"])
            assert np.linalg.norm(actual - target) <= 0.10
    rejected = result["noise_audit"]["rejection_reproduced"]
    if task["expectation"] == "ESTIMATOR_REFUSAL":
        assert m["status"] == "FAILED" and not m["completed_landing"]
        assert rejected is not None and task["expected_reason"] in rejected["reason"]
        assert str(transport["estimator_status"]).upper() == "INVALID"
        assert transport["rejected_at_s"] == rejected["time_s"]
        assert 60 <= rejected["time_s"] <= 60.205
        with path.with_name("controls.jsonl").open() as f:
            controls = [json.loads(line) for line in f]
        assert controls and all(x["time_s"] < rejected["time_s"] for x in controls)
        assert m["sample_count"] * .001 <= rejected["time_s"] + 1e-10
    else:
        assert m["status"] == "COMPLETED" and m["completed_landing"] and rejected is None
    baseline_summary = json.loads((ROOT / spec["baseline_summary"]).read_text())
    frozen = next(x for x in baseline_summary["results"] if x["id"] == task["baseline_case_id"])
    index = json.loads((ROOT / spec["baseline_index"]).read_text())
    campaign = json.loads(Path(index["campaign"]).read_text())
    base = next(x for x in campaign["results"] if x["task"]["id"] == task["baseline_case_id"])
    assert base["status"] == "PASS" and base["state_sha256"] == frozen["state_sha256"]
    baseline = Path(base["physical_manifest"])
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    digests = [hashlib.sha256(), hashlib.sha256()]
    count = 0
    with path.with_name("samples.csv").open() as left, baseline.with_name("samples.csv").open() as right:
        for a, b in zip(csv.DictReader(left), csv.DictReader(right)):
            if float(a["sim_time_s"]) > 60: break
            assert a["sim_time_s"] == b["sim_time_s"]
            for digest, row in zip(digests, (a, b)):
                digest.update(np.array([float(row[k]) for k in fields]).tobytes())
            count += 1
    assert count == 60000 and digests[0].hexdigest() == digests[1].hexdigest()
    result["transport_audit"] = dict(
        status="PASS", baseline_prefix_bit_identical_through_s=60.0,
        baseline_prefix_intervals=count, baseline_prefix_sha256=digests[0].hexdigest(),
        baseline_case_id=task["baseline_case_id"],
        classification="EXPECTED_ESTIMATOR_REFUSAL_NOT_A_SAFE_LANDING" if rejected else "FULL_FLIGHT_PASS",
        no_control_after_refusal_verified=bool(rejected),
        delayed_fusion_supported="delayed_position_fusion" in protocol,
    )
    if "delayed_position_fusion" in protocol:
        records = []
        with path.with_name("estimation.jsonl").open() as trace:
            for line in trace:
                record = json.loads(line)["delayed_position_fusion"]
                if record is not None:
                    assert record["sample_time_s"] < record["arrival_time_s"]
                    assert record["delay_s"] <= .04 + 1e-12
                    assert record["accepted_position_time_s"] <= record["sample_time_s"]
                    records.append(record)
        report = m["delayed_position_fusion_report"]
        assert report["delayed_updates"] == len(records)
        assert report["replayed_intervals"] == sum(r["replayed_intervals"] for r in records)
        assert report["retained_imu_boundaries"] <= 9
        if task['transport']['mode'] == 'DELAY_AFTER' and m['status'] == 'COMPLETED':
            assert records and records[0]['sample_time_s'] == 60.
            assert all(abs(r['delay_s']-.02) < 1e-10 for r in records)
        if task.get('full_baseline_identical'):
            assert m['state_sha256'] == frozen['state_sha256']
        result['transport_audit']['delayed_updates_verified'] = len(records)
        result['transport_audit']['delayed_fusion_report'] = report
    with path.with_name("position-transport-evidence-audit.json").open("x") as f:
        json.dump(result, f, indent=2)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--case", required=True)
    args = parser.parse_args()
    audit(args.manifest, args.case)


if __name__ == "__main__":
    main()
