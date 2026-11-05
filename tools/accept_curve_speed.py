"""Run and audit a predeclared closed-loop curve speed tier."""

import argparse
import csv
from copy import copy
import hashlib
import json
import os
import traceback
import uuid
import zipfile
from collections import Counter
from itertools import islice
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC as CONTINUOUS_SPEC
from navigation.curve_speed import SpeedCurveMission
from navigation.curve_sparse_safety import SparseSafetyMission
from navigation.curve_runway_approach import ApproachRunwayMission
from tools.accept_braking_sight import SPEC as SIGHT_SPEC
from tools.accept_continuous_curve import audit_handoffs, cruise_holds, pva
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, audit_front
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from tools.audit_curve_certificate import polynomial_family, restrict_matrix, verify
from tools.replay_curve_latency import observed_events, timeout_event
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_speed_020_v2.json"


def samples(path):
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        return np.array([[float(row[k]) for k in ("sim_time_s", "vx", "vy", "vz")]
                         for row in csv.DictReader(stream)])


def moving_turns(events, states, floor):
    """Measure heading change on uninterrupted, physically moving curve intervals."""
    commits = [event for event in events if event["kind"] in
               {"certified_local_plan", "rolling_plan_committed", "curve_plan_committed", "mission_fault"}]
    turns = []
    for index, event in enumerate(commits):
        if event["kind"] != "curve_plan_committed":
            continue
        proof = event["proof"]
        start = event["time_s"]
        end = start + proof["duration_s"]
        if index + 1 < len(commits):
            end = min(end, commits[index + 1]["time_s"])
        velocities = states[(states[:, 0] >= start) & (states[:, 0] < end), 1:3]
        speeds = np.linalg.norm(velocities, axis=1)
        if not len(speeds) or speeds[0] < floor:
            continue
        slow = np.flatnonzero(speeds < floor)
        count = slow[0] if len(slow) else len(speeds)
        angles = np.degrees(np.arccos(np.clip(
            (velocities[:count] @ velocities[0]) / (speeds[:count] * speeds[0]), -1., 1.)))
        best = int(angles.argmax())
        turns.append({"start_s": start, "maximum_heading_change_deg": float(angles[best]),
                      "minimum_physical_speed_mps": float(speeds[:best+1].min())})
    return turns


def audit_stop(path, m, fault, prior, states, settings, minimum_entry):
    assert m["status"] == "FAILED" and not m["completed_landing"]
    assert fault["reason"] == "DEPTH_TIMESTAMP_REJECTED"
    assert fault["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
    assert fault["curve_certificate_sha256"] == prior["certificate_sha256"]
    t = fault["time_s"]
    assert prior["start_s"] < t < prior["start_s"] + prior["duration_s"]
    p, v, a = pva(prior, t)
    stop = settings["stop_duration_s"]
    end = p + stop * v / 2 + stop**2 * a / 12
    expected = np.array([p, p + stop*v/5, p + 2*stop*v/5 + stop**2*a/20, end, end, end])
    points = np.array(fault["stop_control_points_enu_m"])
    assert np.max(np.abs(points - expected)) <= 1e-10
    assert np.all(points >= prior["center_low_enu_m"]) and np.all(points <= prior["center_high_enu_m"])
    if "span_certificates" in prior:
        assert any(part["start_s"] - 1e-10 <= t <= part["start_s"] + part["duration_s"] + 1e-10
                   and np.all(points >= part["center_low_enu_m"])
                   and np.all(points <= part["center_high_enu_m"])
                   for part in prior["span_certificates"])
    index = np.searchsorted(states[:, 0], t - 1e-10)
    entry_speed = float(np.linalg.norm(states[index, 1:]))
    assert entry_speed >= minimum_entry
    continuous = m["continuous_audit"]
    assert continuous["braking_displacement_m"] <= settings["stop_distance_m"]
    dwell = continuous["stop_dwell_completed_at_s"] - t
    assert dwell <= settings["stop_deadline_s"]
    recorded_fault = m["observed_navigation"]["mission"]["fault"]
    assert all(recorded_fault[key] == value for key, value in fault.items() if key != "kind")
    hover_time = recorded_fault["hover_verified_at_s"]
    assert hover_time >= t + stop + settings["stop_hold_s"] - 1e-9
    assert np.linalg.norm(m["final_state"][3:6]) <= settings["stop_speed_mps"]
    gates = m["protocol"]["gates"]
    # A fault is supposed to stop at its certified endpoint. Compute the
    # arrival and hover metrics there, rather than at the abandoned goal.
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        tail = np.array([[float(row[key]) for key in ("px", "py", "pz", "vx", "vy", "vz")]
                         for row in csv.DictReader(stream)
                         if hover_time - gates["arrival_dwell_s"] <= float(row["sim_time_s"])
                         <= hover_time + 1e-10])
    assert len(tail) >= round(gates["arrival_dwell_s"] / m["dt_physics_s"])
    errors = np.linalg.norm(tail[:, :3] - points[-1], axis=1)
    hover_metrics = {"arrival_error_m": float(errors.max()),
                     "arrival_speed_mps": float(np.linalg.norm(tail[:, 3:], axis=1).max()),
                     "hover_tail_rms_m": float(np.sqrt(np.mean(errors**2)))}
    measured = m["metrics"] | hover_metrics
    for key, cap in gates.items():
        if key in measured:
            assert measured[key] <= cap + 1e-10, key
    for key, value in m["estimation_metrics"].items():
        assert value <= m["estimated_protocol"]["gates"][key] + 1e-10, key
    return {"time_s": t, "entry_speed_mps": entry_speed, "stop_dwell_after_s": dwell,
            "braking_displacement_m": continuous["braking_displacement_m"],
            "hover_verified_at_s": hover_time, "certified_stop_hover_metrics": hover_metrics}


def reference_stop_displacement_bound(proof):
    controls = np.asarray(proof["controls_enu_m"])
    _, net = polynomial_family(controls, proof["duration_s"], proof["stop_duration_s"])
    relative = net - controls[:, None, :]
    # Bound displacement from each starting point, including stops that were
    # never executed. The ordinary certificate also verifies world coverage.
    restrictions = np.array([restrict_matrix(5, i / 8, (i + 1) / 8) for i in range(8)])
    patches = np.einsum("aij,jkd,blk->abild", restrictions, relative, restrictions)
    return float(np.linalg.norm(patches, axis=-1).max()) + 1e-9


def verify_runway_spans(space, proof, limits, depth, *, require_axis=True):
    pieces = proof["span_certificates"]
    assert proof["accepted"] and proof["reason"] == "FULL_VOLUME_COVERED"
    assert len(pieces) == 2**depth
    assert proof["map_revision"] == space.revision
    assert proof["frame_sequences"] == [v.packet.sequence for v in space.evidence_views]
    assert proof["original_envelope_radius_m"] == space.radius
    identity = {k: v for k, v in proof.items() if k not in {"wall_s", "certificate_sha256"}}
    assert hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":"), allow_nan=False)
                          .encode()).hexdigest() == proof["certificate_sha256"]
    controls = np.array(proof["controls_enu_m"])
    duration = proof["duration_s"] / len(pieces)
    if require_axis:
        assert np.count_nonzero(controls[0] - controls[-1]) == 1
    audits = []
    for i, part in enumerate(pieces):
        u, v = i / len(pieces), (i + 1) / len(pieces)
        assert part["start_s"] == proof["start_s"] + i * duration
        assert part["duration_s"] == duration and part["stop_duration_s"] == proof["stop_duration_s"]
        assert np.max(np.abs(restrict_matrix(5, u, v) @ controls - part["controls_enu_m"])) <= 1e-10
        assert np.all(np.array(part["center_low_enu_m"]) >= proof["center_low_enu_m"])
        assert np.all(np.array(part["center_high_enu_m"]) <= proof["center_high_enu_m"])
        checked = verify(space, part, limits)
        for key in limits:
            assert checked["independent_motion_extrema"][key] <= proof["motion_bounds"][key] + 1e-10
            assert checked["independent_brake_family_bounds"][key] <= proof["brake_family_bounds"][key] + 1e-10
        audits.append(checked)
    return {"status": "PASS", "continuous_parameter_partition": True, "spans": audits}


def audit_tracking_retries(path, protocol, events, policy):
    retries = [e for e in events if e["kind"] == "tracking_retry"]
    attempts = {e["time_s"]: e for e in events if e["kind"] == "rolling_attempt"}
    indices = {round(e["time_s"] * 1000) for e in retries}
    estimates = {e["sample_index"]: e for e in rows(path.with_name("estimation.jsonl"))
                 if e["sample_index"] in indices}
    assert len({e["first_rejected_at_s"] for e in retries}) == len(retries)
    for event in retries:
        t = event["time_s"]
        first = event["first_rejected_at_s"]
        assert attempts[first]["reason"] == "TRACKING_NOT_READY"
        assert attempts[t]["reason"] == event["outcome"]
        assert 0 < t - first <= policy["window_s"] + 1e-10
        assert event["segment_end_s"] - t >= policy["minimum_remaining_s"]
        assert event["reference_speed_mps"] >= policy["minimum_reference_speed_mps"]
        estimate = estimates[round(t * 1000)]
        assert estimate["source"] == event["source"] == "ESTIMATED"
        error = np.linalg.norm(np.array(estimate["estimate_state"][:3]) - event["reference_position_enu_m"])
        assert abs(error - event["position_error_m"]) <= 1e-10
        assert error <= protocol["navigation"]["settled_error_m"] + 1e-10
    return retries


def audit(path, tier, task, continuous, sight):
    m = read(path)
    denied = task.get("deny_turn", False)
    if not task["inject_stale_depth"] and not denied:
        assert m["status"] == "COMPLETED", m["reason"]
    protocol = m["known_map_protocol"]
    runway = tier.get("runway")
    turn = tier.get("runway_turn")
    assert protocol.get("runway") == runway
    assert protocol.get("runway_turn") == turn
    if turn:
        continuous = {**continuous, "settings": {**continuous["settings"],
                                                  "maximum_lookahead_m": turn["maximum_lookahead_m"]}}
    if runway:
        assert protocol["sensor"]["range_m"] == runway["sensor_range_m"]
        for key, value in runway.get("scan_resolution", {}).items():
            assert protocol["sensor"][key] == value
        for key in ("stop_duration_s", "stop_distance_m", "stop_deadline_s"):
            assert protocol["mission"][key] == runway[key]
        front = sight["front"]
        sight = {**sight, "front": {**front, "camera": {**front["camera"], "range_m": runway["sensor_range_m"]}}}
    assert m["dt_physics_s"] == .001 and m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
    assert m["observed_navigation"]["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
    spatial = m["continuous_audit"]
    assert spatial["collision_count"] == spatial["clearance_violations"] == 0
    assert spatial["interval_count"] == m["sample_count"]
    assert spatial["minimum_surface_clearance_lower_bound_m"] >= protocol["minimum_surface_clearance_m"]
    limits = m["protocol"]["reference_limits"] | protocol["reference_limit_overrides"]
    assert limits["speed_mps"] == tier["reference_speed_mps"]
    for key, limit in tier.get("reference_dynamics_overrides", {}).items():
        assert limits[key] == limit
    if "maximum_physical_speed_mps" in tier:
        assert m["protocol"]["gates"]["maximum_speed_mps"] == tier["maximum_physical_speed_mps"]
    assert protocol.get("horizontal_feedforward") == tier.get("horizontal_feedforward")
    assert protocol.get("vertical_reference_limits") == tier.get("vertical_reference_limits")
    assert protocol.get("tracking_retry") == tier.get("tracking_retry")
    assert protocol.get("horizontal_tracking_gains") == tier.get("horizontal_tracking_gains")
    if gains := tier.get("horizontal_tracking_gains"):
        assert m["protocol"]["outer"]["horizontal_kp"] == gains["kp"]
        assert m["protocol"]["outer"]["horizontal_kd"] == gains["kd"]
    states = samples(path)
    assert len(states) == m["sample_count"]
    assert np.linalg.norm(states[:, 1:], axis=1).max() <= m["protocol"]["gates"]["maximum_speed_mps"]
    events, proofs, stop, denials = [], [], None, []
    for event, space, prior, _ in observed_events(path, protocol):
        events.append(event)
        if event["kind"] == "curve_plan_committed":
            proof = event["proof"]
            assert proof["stop_duration_s"] == protocol["mission"]["stop_duration_s"]
            if "span_certificates" in proof:
                curved_spans = event.get("independently_certified_chord", False)
                depth = turn["turn_split_depth"] if curved_spans else turn["split_depth"]
                certificate_audit = verify_runway_spans(space, proof, limits, depth, require_axis=not curved_spans)
                if curved_spans:
                    scratch = copy(space)
                    scratch.certified_capsules = space.certified_capsules.copy()
                    start, end = np.array(proof["controls_enu_m"])[[0, -1]]
                    assert scratch.certify(start, end, proof["spatial_depth"])[0]
            else:
                certificate_audit = verify(space, proof, limits)
            verified = {"sha256": proof["certificate_sha256"], "audit": certificate_audit}
            if tier.get("report_reference_stop_displacement"):
                verified["reference_stop_displacement_bound_m"] = reference_stop_displacement_bound(proof)
            if runway:
                assert event["runway"] is True
                assert (verified["reference_stop_displacement_bound_m"]
                        + 2 * protocol["tracking_budget_m"] <= runway["stop_distance_m"])
            proofs.append(verified)
        if event["kind"] == "active_curve_decision" and event["outcome"] == "ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR":
            assert prior["certificate_sha256"] == event["retained_certificate_sha256"]
            denials.append({"time_s": event["time_s"], "retained_certificate_sha256": prior["certificate_sha256"],
                            "candidate_certificate_sha256": event["proof"]["certificate_sha256"],
                            "audit": (verify_runway_spans(space, event["proof"], limits,
                                                          turn["turn_split_depth"], require_axis=False)
                                      if "span_certificates" in event["proof"]
                                      else verify(space, event["proof"], limits))})
        if event["kind"] == "mission_fault" and task["inject_stale_depth"]:
            assert prior is not None
            stop = audit_stop(path, m, event, prior, states, protocol["mission"],
                              tier["gates"]["minimum_turn_fault_entry_speed_mps"]
                              if "fault_after_active_splice_s" in task
                              else tier["gates"]["minimum_fault_entry_speed_mps"])
    assert proofs and len(proofs) == m["observed_navigation"]["rolling"]["curve_commits"]
    handoffs = audit_handoffs(path, continuous, m)
    active = m["observed_navigation"]["rolling"]["active_curve_splices"]
    front = None
    if any(event["kind"] == "front_depth_gate" for event in events):
        front = audit_front(path, m, sight, "sight_nominal")
        assert len(front["front_supported_active_commit_times_s"]) == active
    else:
        assert active == 0
    gates = tier["gates"]
    turns = moving_turns(events, states, gates["minimum_turn_physical_speed_mps"])
    navigation_start = next(e["time_s"] for e in events if e["kind"] == "mission_transition"
                            and e["to"] == "NAVIGATE")
    navigation_end = next((e["time_s"] for e in events if e["kind"] == "mission_transition"
                           and e["to"] == "LAND"), states[-1, 0])
    cruise = states[(states[:, 0] >= navigation_start) & (states[:, 0] <= navigation_end), 1:3]
    cruise_peak = float(np.linalg.norm(cruise, axis=1).max())
    if task["inject_stale_depth"]:
        assert stop is not None
        injection, = [e for e in events if e["kind"] == "mission_fault_injection"]
        if "fault_after_active_splice_s" in task:
            accepted_turn, = [event for event in events if event["kind"] == "curve_plan_committed"
                              and "prior_certificate_sha256" in event]
            context = injection["context"]
            assert active == 1 and len(proofs) == 2
            assert context["certificate_sha256"] == accepted_turn["proof"]["certificate_sha256"]
            scheduled = accepted_turn["time_s"] + task["fault_after_active_splice_s"]
            assert context["scheduled_fault_s"] == scheduled
            assert scheduled - 1e-10 <= stop["time_s"] < scheduled + protocol["sensor"]["period_s"] + 1e-10
            assert context["curve_start_s"] == accepted_turn["time_s"]
            fault_velocity = states[np.searchsorted(states[:, 0], stop["time_s"] - 1e-10), 1:3]
            join_velocity = states[np.searchsorted(states[:, 0], accepted_turn["time_s"] - 1e-10), 1:3]
            heading = float(np.degrees(np.arccos(np.clip(
                fault_velocity @ join_velocity / (np.linalg.norm(fault_velocity) * np.linalg.norm(join_velocity)),
                -1., 1.))))
            assert heading >= tier["gates"]["minimum_fault_heading_change_deg"]
            stop["heading_change_before_fault_deg"] = heading
        if "fault_trigger_estimated_speed_mps" in task:
            context = injection["context"]
            assert injection["time_s"] == stop["time_s"]
            assert 0 < injection["time_s"] - context["estimate_time_s"] <= .01 + 1e-10
            estimate = next(e for e in rows(path.with_name("estimation.jsonl"))
                            if e["time_s"] == context["estimate_time_s"])
            assert estimate["source"] == "ESTIMATED"
            assert abs(np.linalg.norm(estimate["estimate_state"][3:6]) - context["estimate_speed_mps"]) < 1e-12
            assert context["estimate_speed_mps"] >= task["fault_trigger_estimated_speed_mps"]
            assert context["certificate_sha256"] == m["observed_navigation"]["mission"]["fault"][
                "curve_certificate_sha256"]
            stop["trigger_estimated_speed_mps"] = context["estimate_speed_mps"]
    elif not denied:
        if not runway:
            assert max((x["maximum_heading_change_deg"] for x in turns), default=0.) >= gates["minimum_turn_degrees"]
        assert cruise_peak >= gates["minimum_cruise_physical_speed_mps"]
        if not runway and "continuity_reference" not in tier:
            assert active >= 1
        assert m["metrics"]["arrival_speed_mps"] <= m["protocol"]["gates"]["arrival_speed_mps"]
        audit_physics(path)
    result = {"status": "PASS", "manifest": str(path), "manifest_sha256": sha(path),
            "physical_status": m["status"], "sim_s": m["mission_physical_final"]["time_s"],
            "wall_s": m["elapsed_wall_s"], "rtf": m["mission_physical_final"]["time_s"]/m["elapsed_wall_s"],
            "cruise_peak_mps": cruise_peak, "curves": proofs, "active_splices": active,
            "turns": turns, "stop": stop, "front": front,
            "minimum_clearance_m": spatial["minimum_surface_clearance_lower_bound_m"],
            "reference_limits": limits, "metrics": m["metrics"],
            "active_rejections": handoffs["active_rejection_counts"],
            "rolling_rejections": dict(Counter(e["reason"] for e in events if
                                               e["kind"] == "rolling_attempt" and not e["accepted"])),
            "deadline_fallbacks": [e for e in events if timeout_event(e)
                                   or e.get("outcome") == "ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR"]}
    if runway:
        commits = [e for e in events if e["kind"] == "curve_plan_committed"]
        turn_fault = "fault_after_active_splice_s" in task
        assert len(commits) == (2 if turn and not denied and (stop is None or turn_fault) else 1)
        proof = commits[0]["proof"]
        start_s, end_s = proof["start_s"], proof["start_s"] + proof["duration_s"]
        start, end = np.asarray(proof["controls_enu_m"])[[0, -1]]
        leg_m = float(np.linalg.norm(end - start))
        assert leg_m >= runway["minimum_certified_leg_m"]
        probes = [e for e in events if e["kind"] == "front_depth_gate"]
        assert probes and all(e["outcome"] == "MEASURED_FORWARD_PROBE" for e in probes)
        if stop is not None:
            assert 0 <= stop["time_s"] - probes[-1]["time_s"] <= sight["front"]["period_s"] + 1e-10
        actual = states[(states[:, 0] >= start_s) & (states[:, 0] < end_s), 1:3]
        fast = np.linalg.norm(actual, axis=1) >= runway["sustained_speed_mps"]
        edges = np.flatnonzero(np.diff(np.r_[False, fast, False]))
        sustained = float((edges[1::2] - edges[::2]).max(initial=0) * m["dt_physics_s"])
        if stop is None:
            assert sustained >= runway["minimum_sustained_s"]
        result["runway"] = {
            "leg_m": leg_m, "reference_duration_s": proof["duration_s"],
            "sustained_speed_threshold_mps": runway["sustained_speed_mps"],
            "longest_sustained_s": sustained, "front_probe_count": len(probes),
            "required_forward_m": [min(e["required_forward_m"] for e in probes),
                                   max(e["required_forward_m"] for e in probes)],
        }
        if turn and not denied and stop is None:
            accepted = commits[-1]
            assert active == 1 and accepted["planning_wall_s"] <= sight["sight"]["active_planning_budget_s"]
            join = accepted["time_s"]
            entry = float(np.linalg.norm(states[np.searchsorted(states[:, 0], join - 1e-10), 1:3]))
            assert entry >= turn["minimum_join_physical_speed_mps"]
            observed_turn, = [item for item in turns if item["start_s"] == join]
            assert observed_turn["maximum_heading_change_deg"] >= tier["gates"]["minimum_turn_degrees"]
            result["runway_turn"] = {"join_speed_mps": entry,
                                     "join_wall_s": accepted["planning_wall_s"], **observed_turn}
        if denied:
            denial, = denials
            assert active == 0 and denial["retained_certificate_sha256"] == proof["certificate_sha256"]
            fault = m["observed_navigation"]["mission"]["fault"]
            assert m["status"] == "FAILED" and not m["completed_landing"]
            assert fault["reason"] == "RUNWAY_TURN_NOT_ADMITTED" and fault["time_s"] >= end_s
            assert fault["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
            assert fault["hover_verified_at_s"] >= fault["time_s"] + runway["stop_duration_s"] - 1e-10
            assert np.linalg.norm(np.array(m["final_state"][:3]) - end) <= protocol["tracking_budget_m"]
            assert np.linalg.norm(m["final_state"][3:6]) <= protocol["mission"]["stop_speed_mps"]
            assert spatial["braking_displacement_m"] <= runway["stop_distance_m"]
            retained = {**denial, "old_end_s": end_s, "hover_verified_at_s": fault["hover_verified_at_s"]}
            if "straight_reference" in turn:
                reference = Path(turn["straight_reference"]["manifest"])
                assert sha(reference) == turn["straight_reference"]["manifest_sha256"]
                count = round(end_s / m["dt_physics_s"]) + 1
                with (path.with_name("samples.csv").open("rb") as actual,
                      reference.with_name("samples.csv").open("rb") as expected):
                    for a, b in zip(islice(actual, count), islice(expected, count), strict=True):
                        assert a == b
                assert m["sample_count"] >= count - 1
                retained["physical_prefix_samples_identical"] = count - 1
            else:
                with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
                    retained_errors = [
                        np.linalg.norm(np.array([float(row[k]) for k in ("px", "py", "pz")])
                                       - pva(proof, t)[0])
                        for row in csv.DictReader(stream)
                        if (t := float(row["sim_time_s"])) >= denial["time_s"] and t <= end_s
                    ]
                retained["maximum_retained_tracking_error_m"] = float(max(retained_errors))
                assert retained["maximum_retained_tracking_error_m"] <= protocol["tracking_budget_m"]
            result["denied_turn"] = retained
    if tier.get("sparse_approach"):
        from navigation.forest import configuration as forest_configuration
        forest, _, _ = forest_configuration(1)
        case, = protocol["reachable"]
        assert case["start_m"] == forest["start_m"] and case["goal_m"] == forest["goal_m"]
        entry, = [e for e in events if e["kind"] == "approach_complete"]
        assert entry["source"] == "ESTIMATED"
        assert entry["launch_enu_m"] == turn["launch_enu_m"]
        entry_index = round(entry["time_s"] / m["dt_physics_s"])
        estimate = next(e for e in rows(path.with_name("estimation.jsonl")) if e["sample_index"] == entry_index)
        assert entry["position_used_enu_m"] == estimate["estimate_state"][:3]
        assert entry["velocity_used_enu_mps"] == estimate["estimate_state"][3:6]
        assert np.linalg.norm(np.array(entry["position_used_enu_m"]) - entry["launch_enu_m"]) <= protocol["navigation"]["settled_error_m"]
        assert np.linalg.norm(entry["velocity_used_enu_mps"]) <= protocol["navigation"]["settled_speed_mps"]
        approach = [e for e in events if e["kind"] == "certified_local_plan" and e["time_s"] < entry["time_s"]]
        assert len(approach) == entry["prior_plans"] and len(approach) >= 1
        assert approach[0]["start_enu_m"] == forest["start_m"]
        assert approach[-1]["target_enu_m"] == turn["launch_enu_m"]
        budget_before = sum(np.linalg.norm(np.array(e["target_enu_m"]) - e["start_enu_m"]) for e in approach)
        assert abs(budget_before - entry["reference_budget_before_m"]) < 1e-10
        for before, after in zip(approach, approach[1:]):
            assert before["target_enu_m"] == after["start_enu_m"]
        commit, = [e for e in events if e["kind"] == "curve_plan_committed" and e["time_s"] == entry["time_s"]]
        assert entry["retained_map_revision"] == commit["proof"]["map_revision"]
        result["approach"] = {"certified_segments": len(approach), "completed_at_s": entry["time_s"],
                              "reference_budget_m": budget_before, "launch_enu_m": entry["launch_enu_m"]}
    if reference := tier.get("nominal_reference"):
        baseline = Path(reference["manifest"])
        assert sha(baseline) == reference["manifest_sha256"]
        expected_events = list(rows(baseline.with_name("events.jsonl")))
        expected, = [e["proof"] for e in expected_events if e["kind"] == "curve_plan_committed"
                     and "prior_certificate_sha256" in e]
        proposed_sha = (denials[0]["candidate_certificate_sha256"] if denied else proofs[-1]["sha256"])
        assert proposed_sha == expected["certificate_sha256"]
        until = denials[0]["time_s"] if denied else stop["time_s"]
        count = round(until / m["dt_physics_s"])
        with path.with_name("samples.csv").open("rb") as actual, baseline.with_name("samples.csv").open("rb") as before:
            pairs = zip(islice(actual, count + 1), islice(before, count + 1), strict=True)
            compared = 0
            for a, b in pairs:
                assert a == b
                compared += 1
        assert compared == count + 1
        result["nominal_comparison"] = {"physical_samples_identical": count, "until_s": until,
                                         "identical_turn_certificate": proposed_sha}
    if "continuity_reference" in tier:
        policy = tier.get("tracking_retry")
        retries = audit_tracking_retries(path, protocol, events, policy) if policy else []
        baseline = tier["continuity_reference"]
        baseline_path = Path(baseline["manifest"])
        assert sha(baseline_path) == baseline["manifest_sha256"]
        before = read(baseline_path)
        assert before["status"] == "COMPLETED"
        original = before["known_map_protocol"]
        for key in ("reachable", "sensor", "navigation", "measurement_noise", "flight_gate_overrides",
                    "reference_limit_overrides", "horizontal_feedforward", "vertical_reference_limits"):
            assert original[key] == protocol[key], key
        holds = cruise_holds(m)
        previous_holds = cruise_holds(before)
        before_s = before["mission_physical_final"]["time_s"]
        accepted = sum(e["outcome"] == "ACCEPTED" for e in retries)
        result["continuity_comparison"] = {"reference": baseline, "original_sim_s": before_s,
                                           "original_holds": previous_holds, "candidate_holds": holds,
                                           "accepted_retries": accepted, "retries": retries}
        if ((policy and not accepted) or active < tier.get("minimum_active_splices", 1)
                or holds["total_s"] >= previous_holds["total_s"] or result["sim_s"] >= before_s):
            result["status"] = "FAIL_CONTINUITY_TARGET"
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--protocol", type=Path, default=SPEC)
    parser.add_argument("--resume-from", type=Path, help="Re-audit saved flights after an audit-only fix")
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(name) != "1":
            parser.error(f"Set {name}=1 before running acceptance")
    tier = read(args.protocol)
    for name, digest in tier["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    if prerequisite := tier.get("prerequisite"):
        evidence = Path(prerequisite["path"])
        assert sha(evidence) == prerequisite["sha256"]
        assert read(evidence)["status"] == "PASS"
    base = read(ROOT / "configs/autonomy/phase2_truth_navigation.json")
    continuous, sight = read(CONTINUOUS_SPEC), read(FRONT_SPEC) | read(SIGHT_SPEC)
    output = args.output_root.resolve() / (tier["protocol_id"] + "-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(args.protocol.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)
    archived = {}
    if args.resume_from:
        prior = args.resume_from.resolve()
        assert sha(prior / "protocol.json") == sha(args.protocol)
        previous_sources = read(prior / "source.json")["source_sha256"]
        current_sources = read(output / "source.json")["source_sha256"]
        assert current_sources.keys() == previous_sources.keys()
        with zipfile.ZipFile(prior / "source.zip") as archive:
            for name, digest in previous_sources.items():
                assert hashlib.sha256(archive.read(name)).hexdigest() == digest
                if name != "tools/accept_curve_speed.py":
                    assert current_sources[name] == digest, name
        previous_result = prior / "result.json"
        archived = read(previous_result)["trials"]
        write(output / "prior-audit.json", {"path": str(previous_result), "sha256": sha(previous_result)})
    trials = {}
    for task in tier["tasks"]:
        identity = task["id"]
        folder = output / identity
        folder.mkdir()
        if identity in archived:
            path = Path(archived[identity]["manifest"])
        else:
            try:
                if tier.get("sparse_approach"):
                    mission_class = ApproachRunwayMission
                else:
                    mission_class = SparseSafetyMission if tier.get("sparse_safety") else SpeedCurveMission
                mission = mission_class(tier, task, base, continuous, sight)
                run_scenario(identity, estimated=True, mission=mission, output_root=folder,
                             measurement_noise=mission.protocol["measurement_noise"])
            except Exception:
                (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
            path = next(folder.glob("*/manifest.json"), None)
        try:
            assert path is not None
            result = audit(path, tier, task, continuous, sight)
        except Exception:
            (folder / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            result = {"status": "FAIL", "manifest": str(path) if path else None}
        trials[identity] = result
        write(folder / "result.json", result)
        print(json.dumps({"case": identity, "status": result["status"]}), flush=True)
        if result["status"] != "PASS":
            break
    source_check(output)
    unrun = [task["id"] for task in tier["tasks"] if task["id"] not in trials]
    passed = all(trial["status"] == "PASS" for trial in trials.values()) and not unrun
    write(output / "result.json", {"status": "PASS" if passed else "FAIL", "trials": trials, "unrun": unrun})
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
