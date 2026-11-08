"""Independent two-moving-main, retired-tail budget and physical progress audit."""

import copy
import csv
import hashlib
import pickle
from collections import Counter
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame, view_rotation
from core.state import QuadState
from navigation.async_curve_worker import restore_map
from navigation.observed_map import ObservedMap
from navigation.unknown import navigator_settings
from tools.accept_continuous_curve import pva
from tools.accept_curve_forward import audit_front
from tools.accept_curve_speed import audit_stop, samples, verify_runway_spans
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics
from tools.audit_async_curve import equal_snapshot
from tools.audit_curve_certificate import restrict_matrix
from tools.audit_through_curve import verify


def audit(path, spec, role, *, require_continuous_bridge=True, expected_commits=None,
          captured_requests=None):
    m = read(path)
    protocol = m["known_map_protocol"]
    assert protocol["through_live"]["settings"] == spec["through_settings"]
    assert protocol["through_chain"]["role"] == role
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    source_audit = audit_sources(path, m)
    assert m["ground_attitude_execution"] == "EXPLICIT_UNIT_ATTITUDE_GROUND_VIEW_V1"
    events = list(rows(path.with_name("events.jsonl")))
    packets = {p["sequence"]: p for p in rows(path.with_name("depth.jsonl"))}
    indices = {round(e["time_s"] / .001) for e in events if e["kind"] in
               {"depth_map_update", "async_request", "curve_plan_committed"}}
    estimates = {r["sample_index"]: r for r in rows(path.with_name("estimation.jsonl"))
                 if r["sample_index"] in indices}
    space = ObservedMap(navigator_settings(protocol))
    requests = {}
    prior = bundle = takeoff_end = fault = commit = None
    commits, bundles = [], []
    cumulative = 0.
    for event in events:
        kind = event["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[event["frame_sequence"]])
            pose = estimates[packet.sample_index]
            state = QuadState.from_vector(np.array(pose["estimate_state"]))
            assert pose["source"] == event["localization_source"] == "ESTIMATED"
            assert np.array_equal(state.position_world_m, event["position_used_enu_m"])
            assert np.array_equal(state.attitude_wb, event["attitude_used_wxyz"])
            if (bundle is not None and event["time_s"]
                    < bundle["tail_start_s"] + bundle["tail_duration_s"]):
                rotation = state.rotation_wb @ view_rotation(packet.view_index,
                                                            packet.scan_roll_rad)
                hits = state.position_world_m + (space.rays[packet.hit_mask]
                       * packet.ranges_m[packet.hit_mask, None]) @ rotation.T
                for proof in bundle["proofs"].values():
                    no_hits(proof, hits, space.radius - space.margin)
            space.update(packet, state, "ESTIMATED")
        elif kind == "bootstrap_certificate":
            assert space.bootstrap(protocol["navigation"]) == event["accepted"]
        elif kind == "mission_corridor" and event["accepted"]:
            start, end = np.array(event["start_enu_m"]), np.array(event["end_enu_m"])
            assert space.certify(start, end, 7)[0]
            if event["phase"] == "TAKEOFF":
                takeoff_end = end
        elif kind == "mission_transition" and event["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            space.spheres.append((takeoff_end, space.radius))
        elif kind == "certified_local_plan":
            start, end = np.array(event["start_enu_m"]), np.array(event["target_enu_m"])
            assert space.certify(start, end, 7)[0]
            space.spheres.append((end, space.radius))
            cumulative += float(np.linalg.norm(end - start))
        elif kind == "async_request":
            f = path.parent / "async-proposals" / event["request_file"]
            assert sha(f) == event["request_sha256"]
            request = pickle.loads(f.read_bytes())
            assert hashlib.sha256(request["map_bytes"]).hexdigest() == event["snapshot_sha256"]
            equal_snapshot(space, restore_map(request["map_bytes"]))
            assert request["estimated_state"] == estimates[event["request_step"]]["estimate_state"]
            assert request["prior_sha256"] == prior["certificate_sha256"]
            requests[event["request_id"]] = (request, copy.deepcopy(space), prior, event)
        elif kind == "curve_plan_committed":
            proof = event["proof"]
            if not event.get("async"):
                verify_runway_spans(space, proof, spec["certificate_settings"]["limits"], 2)
                space.certified_capsules.append(tuple(np.array(proof["controls_enu_m"])[[0, -1]]))
                cumulative = event["cumulative_reference_budget_m"]
            else:
                commit = event
                commits.append(event)
                request, snapshot, old, requested = requests[event["request_id"]]
                assert event["time_s"] == request["join_s"]
                assert event["physics_steps_advanced"] == \
                    spec["async_settings"]["lead_physics_steps"]
                assert event["planning_wall_s"] < .1
                controls = np.array(old["controls_enu_m"])
                u = (event["time_s"] - old["start_s"]) / old["duration_s"]
                prefix = restrict_matrix(5, 0., u) @ controls
                def charge(points):
                    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
                retired = (bundle["combined_control_polygon_m"] if bundle is not None
                           else charge(controls))
                expected_budget = (cumulative - retired + charge(prefix)
                                   + event["charged_control_polygon_m"])
                assert abs(retired - event["replaced_full_curve_charge_m"]) <= 1e-10
                assert abs(charge(prefix) - event["executed_prefix_charge_m"]) <= 1e-10
                assert abs(expected_budget - event["cumulative_reference_budget_m"]) <= 1e-10
                cumulative = expected_budget
                np.testing.assert_allclose(pva(old, event["time_s"]), pva(proof, event["time_s"]),
                                           atol=1e-10, rtol=0.)
                # Recheck all measured hits between the sealed snapshot and activation.
                for update in events:
                    if (update["kind"] == "depth_map_update" and requested["time_s"]
                            < update["time_s"] <= event["time_s"]):
                        packet = DepthFrame(**packets[update["frame_sequence"]])
                        state = QuadState.from_vector(np.array(estimates[packet.sample_index]
                                                               ["estimate_state"]))
                        rotation = state.rotation_wb @ view_rotation(packet.view_index,
                                                                    packet.scan_roll_rad)
                        hits = state.position_world_m + (space.rays[packet.hit_mask]
                               * packet.ranges_m[packet.hit_mask, None]) @ rotation.T
                        raw_result = path.parent / "async-proposals" / (request["request_id"]
                                                                      + ".result.pkl")
                        candidate = pickle.loads(raw_result.read_bytes())["bundle"]
                        for part in candidate["proofs"].values():
                            no_hits(part, hits, space.radius - space.margin)
            space.spheres.append((np.array(proof["controls_enu_m"][-1]), space.radius))
            prior = proof
        elif kind == "through_bundle_committed":
            previous_bundle = bundle
            bundle = event["bundle"]
            bundles.append(bundle)
            assert event["chain_ordinal"] == len(bundles)
            np.testing.assert_allclose(bundle["tail_controls_enu_m"][-1],
                                       spec["chain_settings"]["stop_points_enu_m"][len(bundles)-1],
                                       atol=1e-10, rtol=0.)
            assert event["retired_bundle_sha256"] == (
                previous_bundle["certificate_sha256"] if previous_bundle else None)
            request, snapshot, _, _ = requests[event["request_id"]]
            verify(snapshot, bundle, spec["certificate_settings"])
            assert event["planning_wall_s"] == commit["planning_wall_s"] < .1
            assert event["charged_main_and_tail_m"] == bundle["combined_control_polygon_m"]
            assert event["cumulative_reference_budget_m"] <= \
                protocol["navigation"]["maximum_executed_path_m"]
            np.testing.assert_allclose(pva(bundle["proofs"]["main"], bundle["tail_start_s"])[1],
                                       spec["through_settings"]["terminal_velocity_mps"],
                                       atol=1e-10)
        elif kind == "through_tail_completed":
            assert bundle is not None
            np.testing.assert_allclose(event["stop_enu_m"],
                                       bundle["tail_controls_enu_m"][-1], atol=0.)
            space.spheres.append((np.array(event["stop_enu_m"]), space.radius))
        elif kind == "mission_fault":
            fault = event
    assert bundle is not None and commit is not None, "No moving-main/tail activation"
    expected = (1 if role == "baseline" else 2) if expected_commits is None else expected_commits
    assert expected in (1, 2) and len(commits) == len(bundles) == expected
    selected = list(rows(path.with_name("through-reference.jsonl")))
    proof_index = {p["certificate_sha256"]: p for b in bundles for p in b["proofs"].values()}
    assert selected
    for item in selected:
        proof = proof_index[item["certificate_sha256"]]
        current = max((c for c in commits if c["time_s"] <= item["time_s"]),
                      key=lambda c: c["time_s"])
        active = bundles[commits.index(current)]
        expected = active["proofs"]["main" if item["time_s"] < active["tail_start_s"] else "tail"]
        assert proof["certificate_sha256"] == expected["certificate_sha256"]
        assert item["certificate_sha256"] == proof["certificate_sha256"]
        np.testing.assert_allclose([item["position_m"], item["velocity_mps"],
                                    item["acceleration_mps2"]], pva(proof, item["time_s"]),
                                   atol=1e-10, rtol=0.)
    states = samples(path)
    boundary = bundle["tail_start_s"]
    entry = states[np.searchsorted(states[:, 0], boundary - 1e-10)]
    speed = float(np.linalg.norm(entry[1:]))
    assert speed >= spec["gates"]["minimum_physical_speed_at_tail_mps"]
    assert m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"] >= .25
    stop = None
    digest, count, tracking = hashlib.sha256(), 0, 0.
    end = min(bundle["tail_start_s"] + bundle["tail_duration_s"],
              fault["time_s"] if fault else float("inf"))
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            count += 1
            assert int(row["state_index"]) == count and row["observation_source"] == "ESTIMATED"
            state = np.array([float(row[k]) for k in (
                "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")])
            digest.update(state.astype(np.float64).tobytes())
            t = float(row["sim_time_s"])
            if bundles[0]["main_start_s"] <= t <= end:
                active = max((b for b in bundles if b["main_start_s"] <= t),
                             key=lambda b: b["main_start_s"])
                proof = active["proofs"]["main" if t < active["tail_start_s"] else "tail"]
                tracking = max(tracking, float(np.linalg.norm(state[:3] - pva(proof, t)[0])))
    assert count == m["sample_count"] and digest.hexdigest() == m["state_sha256"]
    assert tracking <= spec["gates"]["maximum_tracking_error_m"]
    if role in {"baseline", "nominal"}:
        assert fault is None
        audit_physics(path)
        assert any(e["kind"] == "through_tail_completed" for e in events)
    else:
        assert role == "stale_tail" and fault is not None
        tail = bundle["proofs"]["tail"]
        assert tail["start_s"] < fault["time_s"] < tail["start_s"] + tail["duration_s"]
        stop = audit_stop(path, m, fault, tail, states, protocol["mission"],
                          spec["gates"]["minimum_tail_fault_entry_speed_mps"])
    root = Path(__file__).resolve().parents[1]
    sight = read(root / "configs/autonomy/curve_forward_v1.json") | read(
        root / "configs/autonomy/curve_braking_sight_v1.json")
    sight["front"]["camera"]["range_m"] = 6.
    front = audit_front(path, m, sight, "sight_nominal")
    assert len(front["front_supported_active_commit_times_s"]) == len(commits)
    if captured_requests is not None:
        captured_requests.update(requests)
    return {"status": "PASS", "active_splices": len(commits),
            "commit_times_s": [c["time_s"] for c in commits],
            "services_s": [c["planning_wall_s"] for c in commits],
            "motion_window": moving_window(
                states, commits, require_bridge=require_continuous_bridge),
            "manifest": str(path), "physical_status": m["status"],
            "samples": m["sample_count"], "sim_s": m["sample_count"] * .001,
            "wall_s": m["elapsed_wall_s"], "tail_boundary_physical_speed_mps": speed,
            "selected_reference_records": len(selected),
            "independent_main_tail_tracking_max_m": tracking,
            "planning_service_s": commit["planning_wall_s"],
            "tail_start_s": boundary, "metrics": m["metrics"], "certified_tail_fault_stop": stop,
            "controller_sources": source_audit,
            "front": front}


def no_hits(proof, hits, radius):
    for part in proof["span_certificates"]:
        gap = np.maximum(np.maximum(np.array(part["center_low_enu_m"]) - hits,
                                    hits - np.array(part["center_high_enu_m"])), 0.)
        assert not np.any(np.linalg.norm(gap, axis=1) < radius - 1e-6)


def audit_sources(path, manifest):
    # Successful runs merge truth_fallback_count into metrics; the existing
    # exception/fault path retains canonical source counters without that merge.
    # Reconstruct from every actual control record, never default a missing key.
    actual = Counter(row["source"] for row in rows(path.with_name("controls.jsonl")))
    assert dict(actual) == manifest["accepted_controller_sources"]
    assert sum(actual.values()) == manifest["accepted_controller_count"] > 0
    assert set(actual) == {"ESTIMATED"}
    fallbacks = sum(count for source, count in actual.items() if source != "ESTIMATED")
    assert fallbacks == 0
    if "truth_fallback_count" in manifest["metrics"]:
        assert manifest["metrics"]["truth_fallback_count"] == fallbacks
    return {"accepted_sources": dict(actual), "truth_fallback_count": fallbacks,
            "independently_counted_control_records": sum(actual.values())}


def moving_window(states, commits, *, require_bridge=True):
    start = commits[0]["time_s"]
    final = commits[-1]["proof"]
    window = states[(states[:, 0] >= start) & (states[:, 0] <= final["start_s"]
                                                             + final["duration_s"] + 3.25)]
    speeds = np.linalg.norm(window[:, 1:], axis=1)
    slow = np.flatnonzero(speeds < .6)
    if len(slow):
        window, speeds = window[:slow[0]], speeds[:slow[0]]
    assert len(window) > 1
    bridge = bool(window[-1, 0] >= commits[-1]["time_s"] + .3)
    if require_bridge:
        assert bridge, "Physical >=0.6m/s window does not bridge the second commit +0.3s"
    vectors = window[:, 1:3]
    angle = np.degrees(np.arccos(np.clip(vectors @ vectors[0] / (
        np.linalg.norm(vectors, axis=1) * np.linalg.norm(vectors[0])), -1., 1.)))
    return {"start_s": float(window[0, 0]), "end_s": float(window[-1, 0]),
            "bridges_last_commit_plus_0_3_s": bridge,
            "duration_s": float(window[-1, 0] - window[0, 0]),
            "minimum_physical_speed_mps": float(speeds.min()),
            "maximum_heading_change_deg": float(angle.max())}
