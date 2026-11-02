"""Two declared formal-plant rolling trials, including an actual post-splice fault stop."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import time
import traceback
import uuid
import zipfile
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from numpy.polynomial import Polynomial

from core.contracts.depth_measurement import DepthFrame
from core.state import rotation_from_quaternion
from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration
from navigation.observed_map import ObservedMap
from navigation.rolling_forest import ROOT, SPEC, RollingForestMission
from navigation.unknown import navigator_settings
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_mission import audit as mission_audit
from tools.audit_takeoff import audit as takeoff_audit
from visualization.journal import source_snapshot


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def closed_evidence(path, name, auditor):
    """Reuse a prior exclusive-write audit only for the identical raw manifest."""
    evidence = path.with_name(name)
    if evidence.exists():
        result = read(evidence)
        assert result["source_manifest_sha256"] == sha(path)
        assert result["status"] == "PASS"
        return result
    return auditor(path)


def extrema(poly):
    points = [0., 1.]
    for root in poly.deriv().roots():
        if abs(complex(root).imag) < 1e-10 and 0 < float(complex(root).real) < 1:
            points.append(float(complex(root).real))
    values = [float(poly(x)) for x in points]
    return min(values), max(values)


def reference(record, t, order):
    p, direction, start, duration, poly = record
    u = np.clip((t - start) / duration, 0, 1)
    scalar = poly.deriv(order)(u) / duration**order
    return direction * scalar + (p if order == 0 else 0)


def replay_rolling(path, limits):
    """Rebuild observed certificates and independently evaluate polynomial extrema/PVA."""
    m = read(path)
    p = m["known_map_protocol"]
    observed = ObservedMap(navigator_settings(p))
    packets = {r["sequence"]: r for r in rows(path.with_name("depth.jsonl"))}
    previous = None
    proofs, joins, faults = 0, [], []
    for e in rows(path.with_name("events.jsonl")):
        kind = e["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[e["frame_sequence"]])
            pose = SimpleNamespace(position_world_m=np.array(e["position_used_enu_m"]),
                                   rotation_wb=rotation_from_quaternion(
                                       np.array(e["attitude_used_wxyz"])))
            observed.update(packet, pose, e["localization_source"])
        elif kind == "bootstrap_certificate":
            assert observed.bootstrap(p["navigation"]) == e["accepted"]
        elif kind == "mission_corridor" and e["accepted"]:
            # Same measurement-only capsule proof; the map never receives the world.
            start, end = np.array(e["start_enu_m"]), np.array(e["end_enu_m"])
            assert observed.certify(start, end, p["navigation"]["certificate_subdivision_depth"])[0]
        elif kind == "mission_transition" and e["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            point = np.array(m["scenario"]["initial_position_m"])
            point[2] = p["navigation"]["cruise_height_m"]
            observed.spheres.append((point, observed.radius))
        elif kind == "certified_local_plan":
            start, end = np.array(e["start_enu_m"]), np.array(e["target_enu_m"])
            assert observed.certify(start, end, p["navigation"]["certificate_subdivision_depth"])[0]
            observed.spheres.append((end, observed.radius))
            d = float(np.linalg.norm(end - start))
            duration = max(1., 1.875 * d / limits["speed_mps"],
                           ((10 / np.sqrt(3)) * d / limits["acceleration_mps2"]) ** .5,
                           (60 * d / limits["jerk_mps3"]) ** (1 / 3))
            duration = np.ceil(duration / .05) * .05
            previous = (start, (end - start) / d, e["time_s"], duration,
                        Polynomial([0, 0, 0, 10 * d, -15 * d, 6 * d]))
        elif kind == "rolling_plan_committed":
            assert previous is not None and e["source"] == "ESTIMATED"
            start, end = np.array(e["start_enu_m"]), np.array(e["target_enu_m"])
            distance = float(np.linalg.norm(end - start))
            assert observed.certify(start, end, p["navigation"]["certificate_subdivision_depth"])[0]
            assert e["frame_sequences"] == [v.packet.sequence for v in observed.evidence_views]
            assert e["map_revision"] == observed.revision
            direction, duration = (end - start) / distance, e["duration_s"]
            poly = Polynomial(e["coefficients"])
            record = (start, direction, e["time_s"], duration, poly)
            errors = [float(np.max(np.abs(reference(previous, e["time_s"], k)
                                        - reference(record, e["time_s"], k)))) for k in range(3)]
            assert max(errors) <= 1e-10, errors
            assert np.linalg.norm(reference(record, e["time_s"], 1)) > .001
            low, high = extrema(poly)
            assert low >= -1e-10 and high <= distance + 1e-10
            for order, key in enumerate(("speed_mps", "acceleration_mps2", "jerk_mps3"), 1):
                low, high = extrema(poly.deriv(order) / duration**order)
                assert max(abs(low), abs(high)) <= limits[key] + 1e-10
                if order == 1:
                    assert low >= -1e-10
            for order in (1, 2):
                assert np.linalg.norm(reference(record, e["time_s"] + duration, order)) < 1e-10
            assert np.linalg.norm(reference(record, e["time_s"] + duration, 0) - end) < 1e-10
            observed.spheres.append((end, observed.radius))
            previous = record
            proofs += 1
            joins.append({"time_s": e["time_s"], "pva_error_max": max(errors),
                          "speed_mps": float(np.linalg.norm(reference(record, e["time_s"], 1))),
                          "bypassed_stop_enu_m": e["bypassed_stop_enu_m"]})
        elif kind == "mission_fault":
            faults.append(e)
    assert proofs == m["observed_navigation"]["rolling"]["commits"] and proofs >= 1
    return {"measurement_only_certificates_reconstructed": proofs, "joins": joins,
            "polynomial_extrema_independently_verified": True, "faults": faults}


def hover_time(m):
    events = m["observed_navigation"]["mission"]["transitions"]
    return sum(b["time_s"] - a["time_s"] for a, b in pairwise(events)
               if a["to"] == "HOVER")


def audit_trial(path, spec, role):
    m = read(path)
    original = configuration(spec["base_case_id"])[2]
    actual = dict(m["known_map_protocol"])
    changes = sorted(k for k in set(original) | set(actual) if original.get(k) != actual.get(k))
    assert changes == ["clearance_audit_execution", "protocol_id", "reachable",
                       "rolling_experiment"]
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
    # Expected-fault closure precedes success-only metric assembly in the frozen runner.
    # Accepted boundary counters exist in both paths and establish the same source gate.
    fallback_count = sum(count for source, count in m["accepted_controller_sources"].items()
                         if source != "ESTIMATED")
    assert fallback_count == 0
    if "truth_fallback_count" in m["metrics"]:
        assert m["metrics"]["truth_fallback_count"] == fallback_count
    limits = spec["reference_limits_unchanged"]
    metrics = m["metrics"]
    for name, value in limits.items():
        assert metrics["reference_" + name] <= value + 1e-10
    # Independent full CSV digest and original physical/estimation gate comparison.
    digest, count = hashlib.sha256(), 0
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            count += 1
            assert row["observation_source"] == "ESTIMATED"
            digest.update(np.array([float(row[k]) for k in fields], dtype=np.float64).tobytes())
    assert digest.hexdigest() == m["state_sha256"] and count == m["sample_count"]
    gates = {**m["protocol"]["gates"], **m["estimated_protocol"]["gates"]}
    for name, value in metrics.items():
        if name in gates:
            assert value <= gates[name] + 1e-10, (name, value, gates[name])
    replay = replay_rolling(path, limits)
    mission = mission_audit(path)
    if role == "nominal":
        assert m["status"] == "COMPLETED" and m["completed_landing"]
        assert m["mission_physical_final"]["contact_pad_count"] == 4
        assert m["mission_physical_final"]["maximum_rotor_speed_radps"] < 1
        baseline_summary = read(ROOT / spec["historical_baseline_summary"])
        baseline = next(r for r in baseline_summary["results"]
                        if r["id"] == spec["historical_baseline_id"])
        assert m["mission_physical_final"]["time_s"] < baseline["sim_time_s"]
        baseline_path = Path(spec["historical_baseline_manifest"])
        assert sha(baseline_path) == spec["historical_baseline_manifest_sha256"]
        baseline_m = read(baseline_path)
        assert baseline_m["state_sha256"] == baseline["state_sha256"]
        assert hover_time(m) < hover_time(baseline_m)
        assert m["observed_navigation"]["local_plans"] >= 12
        replay.update(historical_baseline_duration_s=baseline["sim_time_s"],
                      historical_baseline_hover_s=hover_time(baseline_m), hover_s=hover_time(m))
    else:
        assert m["status"] == "FAILED" and not m["completed_landing"]
        fault = m["observed_navigation"]["mission"]["fault"]
        assert fault["reason"] == "DEPTH_TIMESTAMP_REJECTED"
        assert fault["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
        assert fault["hover_verified_at_s"] is not None
        assert not [r for r in replay["joins"] if r["time_s"] >= fault["time_s"]]
    return {"status": "PASS", "role": role, "manifest": str(path),
            "manifest_sha256": sha(path), "physical_status": m["status"],
            "physical_samples": count, "state_sha256": m["state_sha256"],
            "truth_fallback_count_from_boundary_counters": fallback_count,
            "physical_final": m["mission_physical_final"], "metrics": metrics,
            "original_protocol_changed_keys": changes, "rolling_replay": replay,
            "mission_audit": mission,
            "takeoff_audit": closed_evidence(path, "takeoff-schedule-evidence.json", takeoff_audit),
            "bootstrap_audit": closed_evidence(path, "bootstrap-proof-audit.json",
                                                bootstrap_audit)}


def audit(output, *, archived_sources=False):
    spec = read(output / "protocol.json")
    record = read(output / "runs.json")
    snapshot = read(output / "source.json")
    review = read(output / "runtime-source-close-review.json") if archived_sources else None
    if review:
        assert review["status"] == "PASS_SOURCE_BYTES_MATCH_AT_CLOSE_BEFORE_AUDITOR_FIX"
        assert review["all_source_files_match"]
        assert review["permitted_auditor_only_change"] == "tools/accept_rolling.py"
        assert review["source_zip_sha256"] == sha(output / "source.zip")
        assert review["protocol_sha256"] == sha(output / "protocol.json")
        for r in record:
            assert review["manifest_sha256"][r["role"]] == sha(Path(r["manifest"]))
    with zipfile.ZipFile(output / "source.zip") as archive:
        for relative, digest in snapshot["source_sha256"].items():
            assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
            if not (review and relative == review["permitted_auditor_only_change"]):
                assert sha(ROOT / relative) == digest, f"Runtime source changed: {relative}"
    results = [audit_trial(Path(r["manifest"]), spec, r["role"]) for r in record]
    assert [r["role"] for r in results] == spec["roles"]
    return {"status": "COLLINEAR_ROLLING_DEVELOPMENT_PASS", "date": "2026-11-02",
            "scope": spec["scope"], "output": str(output), "results": results,
            "runtime_sources_unchanged_at_close": True,
            "source_validation": "ARCHIVE_PLUS_CLOSE_REVIEW_AUDITOR_ONLY_REPAIR" if review
            else "ARCHIVE_AND_CURRENT_WORKING_TREE",
            "auditor_source_sha256": sha(Path(__file__)),
            "protocol_sha256": sha(output / "protocol.json"),
            "source_zip_sha256": sha(output / "source.zip"), "limitations": spec["limitations"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path)
    parser.add_argument("--audit-only", type=Path)
    parser.add_argument("--archived-sources", action="store_true",
                        help="allow only the recorded auditor repair after verified source closure")
    args = parser.parse_args()
    if args.audit_only:
        result = audit(args.audit_only.resolve(), archived_sources=args.archived_sources)
        with (args.audit_only / "result.json").open("x", encoding="utf-8") as stream:
            json.dump(result, stream, indent=2)
        print(json.dumps(result), flush=True)
        return
    if args.output_root is None or args.archived_sources:
        parser.error("provide --output-root or --audit-only")
    output = args.output_root.resolve() / ("rolling-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    baseline = Path(spec["historical_baseline_manifest"])
    assert sha(baseline) == spec["historical_baseline_manifest_sha256"]
    (output / "historical-baseline-manifest.json").write_bytes(baseline.read_bytes())
    snapshot = source_snapshot(ROOT, output / "source.zip")
    (output / "source.json").write_text(json.dumps(snapshot, indent=2))
    print(json.dumps({"output": str(output)}), flush=True)
    trials = []
    for role in spec["roles"]:
        folder = output / role
        mission = RollingForestMission(role)
        started = time.perf_counter()
        try:
            run_scenario(mission.case["id"], estimated=True, mission=mission,
                         output_root=folder,
                         measurement_noise=mission.protocol["measurement_noise"])
        except BaseException:
            (output / (role + "-exception.txt")).write_text(traceback.format_exc())
        paths = list(folder.glob("*/manifest.json"))
        assert len(paths) == 1, paths
        m = read(paths[0])
        trials.append({"role": role, "manifest": str(paths[0]), "physical_status": m["status"],
                       "wall_s": time.perf_counter() - started})
        (output / "runs.json").write_text(json.dumps(trials, indent=2))
        print(json.dumps(trials[-1]), flush=True)
        if role == "nominal" and m["status"] != "COMPLETED":
            raise RuntimeError("Nominal flight failed; fault trial unrun; all records retained")
    result = audit(output)
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
