"""Observed-space proof reconstruction and exact complete-flight fallback audit."""

import copy
import hashlib
import math
import pickle
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import QuadState
from navigation.async_curve_worker import restore_map
from navigation.forward_curve import SOURCE
from navigation.observed_map import ObservedMap
from navigation.unknown import navigator_settings
from tools.accept_curve_forward import audit_front
from tools.accept_curve_speed import verify_runway_spans
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics
from tools.audit_async_curve import equal_snapshot
from tools.audit_through_curve import verify
from tools.audit_through_live import audit_sources

ROOT = Path(__file__).resolve().parents[1]


def compare_numeric(path, baseline, files):
    result = {}
    assert read(path)["state_sha256"] == read(baseline)["state_sha256"]
    assert read(path)["sample_count"] == read(baseline)["sample_count"]
    for name in files:
        digest = sha(path.with_name(name))
        assert digest == sha(baseline.with_name(name)), name
        result[name] = digest
    return result


def idle_front(path, manifest, sight):
    """A disabled planner has no proposal gates; still verify every real frame/release."""
    options = sight["front"]
    expected = sight["roles"]["sight_nominal"]
    assert manifest["known_map_protocol"]["forward_experiment"] == {
        "protocol_id": sight["protocol_id"], "role": "sight_nominal",
        "transport_delay_s": expected["transport_delay_s"], "settings": options,
        "sensor_source": SOURCE,
    }
    snapshots = list(rows(path.with_name("front-depth.jsonl")))
    indices = {s["packet"]["sample_index"] for s in snapshots}
    poses = {r["sample_index"]: r for r in rows(path.with_name("estimation.jsonl"))
             if r["sample_index"] in indices}
    rng = np.random.default_rng(options["noise_seed"])
    error, dt = options["range_error_bound_m"], manifest["dt_physics_s"]
    period = manifest["protocol"]["dt_inner_s"]
    frames = {}
    for i, item in enumerate(snapshots):
        frame = DepthFrame(**item["packet"])
        pose = poses[frame.sample_index]
        assert frame.sequence == i and frame.view_index == 0 and frame.scan_roll_rad == 0
        assert frame.source == SOURCE and item["source"] == pose["source"] == "ESTIMATED"
        assert abs(frame.timestamp_s - frame.sample_index * dt) <= 1e-12
        assert pose["time_s"] == item["pose_time_s"] == frame.timestamp_s
        assert frame.sample_index % round(options["period_s"] / dt) == 0
        assert pose["estimate_state"][:3] == item["position_enu_m"]
        assert pose["estimate_state"][6:10] == item["attitude_wxyz"]
        release = frame.timestamp_s + expected["transport_delay_s"]
        assert abs(release - item["scheduled_release_s"]) <= 1e-12
        ranges = np.array(item["ideal_ranges_audit_only_m"])
        free = np.array(item["ideal_free_radius_audit_only_m"])
        assert np.all(free <= ranges + 1e-9)
        measured = np.clip(ranges + rng.uniform(-error, error, len(ranges)) * frame.hit_mask,
                           0., options["camera"]["range_m"])
        assert np.array_equal(frame.ranges_m, measured)
        free = np.maximum(0., np.minimum(measured, free) - error)
        if expected.get("free_radius_cap_m") is not None:
            free = np.minimum(free, expected["free_radius_cap_m"])
        assert np.array_equal(frame.free_radius_m, free)
        frames[i] = item
    releases = [e for e in rows(path.with_name("events.jsonl"))
                if e["kind"] == "front_depth_release"]
    assert len(releases) == len(frames) > 0
    for i, event in enumerate(releases):
        item = frames[i]
        assert event["frame_sequence"] == i and event["source"] == "ESTIMATED"
        assert event["capture_s"] == item["packet"]["timestamp_s"]
        assert event["scheduled_release_s"] == item["scheduled_release_s"]
        at = math.ceil((item["scheduled_release_s"] - 1e-10) / period) * period
        assert abs(event["time_s"] - at) <= 1e-10
    return {"captured_frames": len(frames), "released_frames": len(releases),
            "proposal_gates": 0, "scope": "DISABLED_PLANNER_MEASUREMENT_STREAM_ONLY"}


def observed_replay(path, spec, events):
    protocol = read(path)["known_map_protocol"]
    packets = {p["sequence"]: p for p in rows(path.with_name("depth.jsonl"))}
    indices = {round(e["time_s"] / .001) for e in events
               if e["kind"] in {"depth_map_update", "async_request", "curve_plan_committed"}}
    estimates = {r["sample_index"]: r for r in rows(path.with_name("estimation.jsonl"))
                 if r["sample_index"] in indices}
    space = ObservedMap(navigator_settings(protocol))
    prior = takeoff = None
    requests = []
    for event in events:
        kind = event["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[event["frame_sequence"]])
            pose = estimates[packet.sample_index]
            state = QuadState.from_vector(np.array(pose["estimate_state"]))
            assert pose["source"] == event["localization_source"] == "ESTIMATED"
            assert state.position_world_m.tolist() == event["position_used_enu_m"]
            assert state.attitude_wb.tolist() == event["attitude_used_wxyz"]
            space.update(packet, state, "ESTIMATED")
        elif kind == "bootstrap_certificate":
            assert space.bootstrap(protocol["navigation"]) == event["accepted"]
        elif kind == "mission_corridor" and event["accepted"]:
            start, end = np.array(event["start_enu_m"]), np.array(event["end_enu_m"])
            assert space.certify(start, end, 7)[0]
            if event["phase"] == "TAKEOFF":
                takeoff = end
        elif kind == "mission_transition" and event["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            space.spheres.append((takeoff, space.radius))
        elif kind == "certified_local_plan":
            start, end = np.array(event["start_enu_m"]), np.array(event["target_enu_m"])
            assert space.certify(start, end, 7)[0]
            space.spheres.append((end, space.radius))
        elif kind == "curve_plan_committed":
            assert not event.get("async")
            prior = event["proof"]
            verify_runway_spans(space, prior, spec["mission"]["certificate_settings"]["limits"], 2)
            space.certified_capsules.append(tuple(np.array(prior["controls_enu_m"])[[0, -1]]))
            space.spheres.append((np.array(prior["controls_enu_m"][-1]), space.radius))
        elif kind == "async_request":
            file = path.parent / "async-proposals" / event["request_file"]
            assert sha(file) == event["request_sha256"]
            request = pickle.loads(file.read_bytes())
            assert hashlib.sha256(request["map_bytes"]).hexdigest() == event["snapshot_sha256"]
            equal_snapshot(space, restore_map(request["map_bytes"]))
            assert request["estimated_state"] == estimates[event["request_step"]]["estimate_state"]
            assert request["prior_sha256"] == prior["certificate_sha256"]
            assert request["previous"]["controls"].tolist() == prior["controls_enu_m"]
            assert request["previous"]["start_s"] == prior["start_s"]
            assert request["previous"]["duration_s"] == prior["duration_s"]
            requests.append((event, request, copy.deepcopy(space)))
    return requests


def audit(path, spec, task, folder, baseline=None):
    m = read(path)
    assert m["known_map_protocol"]["through_fallback"] == task
    assert m["known_map_protocol"]["measurement_noise"]["seed"] == spec["noise_seed"]
    assert m["ground_attitude_execution"] == "EXPLICIT_UNIT_ATTITUDE_GROUND_VIEW_V1"
    physics = audit_physics(path)
    sources = audit_sources(path, m)
    events = list(rows(path.with_name("events.jsonl")))
    assert not [e for e in events if e["kind"] in {
        "async_candidate_armed", "through_bundle_committed", "through_reference_transition"}]
    assert not [e for e in events if e["kind"] == "curve_plan_committed" and e.get("async")]
    assert path.with_name("through-reference.jsonl").stat().st_size == 0
    requests = observed_replay(path, spec, events)
    rejected = [e for e in events if e["kind"] == "async_rejected"]
    sight = read(ROOT / "configs/autonomy/curve_forward_v1.json") | read(
        ROOT / "configs/autonomy/curve_braking_sight_v1.json")
    sight["front"]["camera"]["range_m"] = 6.
    candidate_audit = None
    if task["role"] == "disabled":
        assert not requests and not rejected
        assert not [e for e in events if e["kind"] == "front_depth_gate"]
        front = idle_front(path, m, sight)
    else:
        assert len(requests) == len(rejected) == 1
        event, request, snapshot = requests[0]
        assert rejected[0]["request_id"] == request["request_id"]
        assert rejected[0]["retained_certificate_sha256"] == request["prior_sha256"]
        assert rejected[0]["reason"] in task["expected_reasons"]
        reply = pickle.loads((folder / "worker-reply.pkl").read_bytes())
        for key in ("request_id", "snapshot_sha256", "prior_sha256", "join_s"):
            assert reply[key] == request[key]
        if task["role"] == "reject":
            assert request["test_delay_s"] == 0. and reply["accepted"]
            result_file = path.parent / "async-proposals" / (request["request_id"] + ".result.pkl")
            result = pickle.loads(result_file.read_bytes())
            assert result == reply
            candidate_audit = verify(snapshot, reply["bundle"],
                                      spec["mission"]["certificate_settings"])
            assert event["future_start_s"] > rejected[0]["time_s"]
        else:
            assert request["test_delay_s"] == \
                spec["mission"]["async_settings"]["late_worker_delay_s"]
            assert not reply["accepted"] and reply["reason"] == "WORKER_DEADLINE"
        front = audit_front(path, m, sight, "sight_nominal")
        assert not front["front_supported_active_commit_times_s"]
    equality = compare_numeric(path, baseline, spec["numeric_files"]) if baseline else None
    return {"status": "PASS", "manifest": str(path), "physical_status": m["status"],
            "samples": m["sample_count"], "state_sha256": m["state_sha256"],
            "sim_s": m["sample_count"] * .001, "wall_s": m["elapsed_wall_s"],
            "rejections": rejected, "numeric_file_sha256_equal_to_baseline": equality,
            "candidate_main_tail_independent_audit": candidate_audit,
            "front": front, "controller_sources": sources, "physical_audits": physics,
            "maximum_tracking_error_m": m["metrics"]["tracking_max_m"],
            "minimum_clearance_m": m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"]}
