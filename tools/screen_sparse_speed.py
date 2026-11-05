"""Screen 6 m speed candidates against observation-only snapshots of the L1 flight."""

import argparse
from collections import defaultdict
from copy import copy
import math
from pathlib import Path
import time
import traceback
from types import SimpleNamespace
import uuid

import numpy as np

from core.contracts.depth_measurement import calibration
from core.state import rotation_from_quaternion
from navigation.braking_sight import BrakingSightNavigator, LimitedFrontCamera
from navigation.curve_certificate import (
    CurveSegment, brake_family, certify_family, family_bounds, make_curve, norm_bound,
)
from navigation.curve_runway_limited import split_runway_proof
from navigation.planner import PlanningRejected, plan_path
from navigation.screened_depth import ScreenedDepth
from navigation.screened_observed_map import ScreenedObservedMap
from navigation.unknown import navigator_settings
from navigation.world import World
from simulation.scheduler.model import CommittedState, _COMMITTED_STATE_ORIGIN
from tools.accept_curve_coverage import write
from tools.accept_curve_speed import verify_runway_spans
from tools.accept_rolling import read, rows, sha
from tools.audit_curve_certificate import verify

ROOT = Path(__file__).resolve().parents[1]
OPEN = ROOT / "configs/autonomy/curve_speed_100_turn_6m_v2.json"
CONTINUOUS = ROOT / "configs/autonomy/continuous_curve_v1.json"
# The original goal and return waypoints from the recorded L1 flight.
TURN_TARGETS = ((2., -1.5, 2.5), (2.5, -1., 2.5), (2.5, -.5, 2.5), (3., 0., 2.5))
AXES = np.array([(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)])
ANCHOR_TOLERANCE_M = .10


def estimate_pose(position, attitude):
    return SimpleNamespace(position_world_m=np.array(position),
                           rotation_wb=rotation_from_quaternion(np.array(attitude)))


def screen_runway(space, curve, protocol, tier, limits):
    runway, turn = tier["runway"], tier["runway_turn"]
    deadline = time.perf_counter() + protocol["planner"]["timeout_s"]
    try:
        route = plan_path(space, curve.start_m, curve.end_m, protocol["planner"])
    except PlanningRejected as error:
        return {"outcome": error.reason}
    if len(route["points_enu_m"]) != 2:
        return {"outcome": "ROUTE_REQUIRES_BEND"}
    net = brake_family(curve, runway["stop_duration_s"])
    motion, braking = curve.motion_bounds(), family_bounds(net, runway["stop_duration_s"])
    if any(max(motion[key], braking[key]) > limits[key] for key in limits):
        return {"outcome": "DYNAMIC_BOUND"}
    stop_bound = norm_bound(net - curve.controls[:, None, :], (3, 3))
    if stop_bound + 2 * protocol["tracking_budget_m"] > runway["stop_distance_m"]:
        return {"outcome": "STOP_DISTANCE"}
    proof = split_runway_proof(space, curve, runway["stop_duration_s"], limits,
                               protocol["navigation"]["certificate_subdivision_depth"],
                               turn["split_depth"], deadline)
    result = {"outcome": proof["reason"], "proof": proof}
    if proof["accepted"]:
        result["independent_audit"] = verify_runway_spans(space, proof, limits, turn["split_depth"])
    return result


def screen_turn(space, latest, step, runway_curve, reference, target, protocol, tier, continuous, front,
                *, proof_builder=certify_family, proof_audit=verify):
    stop_s = tier["runway"]["stop_duration_s"]
    limits = {"speed_mps": tier["reference_speed_mps"], **tier["reference_dynamics_overrides"]}
    sight = protocol["braking_sight"]
    probe = []
    forward = SimpleNamespace(latest_front=latest, sight=sight, front=front,
                              continuous=continuous, map=space, event=probe.append, source="ESTIMATED",
                              camera_bounds=calibration(front["camera"])[:4])
    prior = {"start_s": runway_curve.start_s, "duration_s": runway_curve.duration_s,
             "motion_bounds": runway_curve.motion_bounds(), "stop_duration_s": stop_s,
             "brake_family_bounds": family_bounds(brake_family(runway_curve, stop_s), stop_s),
             "certificate_sha256": None}
    BrakingSightNavigator._front_allows(forward, step, reference, prior)

    displacement = target - reference.position_ref_world_m
    distance = float(np.linalg.norm(displacement))
    result = {"target_enu_m": target.tolist(), "forward": probe[0]}
    if (distance > tier["runway_turn"]["maximum_lookahead_m"]
            or displacement @ reference.velocity_ref_world_mps <= 0):
        return {**result, "outcome": "TARGET"}
    started = time.perf_counter()
    budget = sight["active_planning_budget_s"]
    try:
        route = plan_path(space, runway_curve.end_m, target, {**protocol["planner"], "timeout_s": budget})
    except PlanningRejected as error:
        return {**result, "outcome": error.reason}
    if len(route["points_enu_m"]) != 2:
        return {**result, "outcome": "ROUTE_REQUIRES_BEND"}
    first = math.ceil(max(1., distance / limits["speed_mps"]) / .25)
    for tick in range(first, first + continuous["maximum_duration_trials"]):
        remaining = budget - (time.perf_counter() - started)
        if remaining <= 0:
            return {**result, "outcome": "TIME_BUDGET"}
        curve = make_curve(reference, step.time_s, target, tick * .25)
        proof = proof_builder(space, curve, stop_s=stop_s, limits=limits,
                               depth=protocol["navigation"]["certificate_subdivision_depth"],
                               timeout_s=remaining)
        if proof["reason"] == "DYNAMIC_BOUND":
            continue
        stop_bound = norm_bound(brake_family(curve, stop_s) - curve.controls[:, None, :], (3, 3))
        elapsed = time.perf_counter() - started
        velocity = np.array([curve.evaluate(t).velocity_ref_world_mps[:2]
                             for t in np.linspace(curve.start_s, curve.end_s, 201)])
        speed = np.linalg.norm(velocity, axis=1)
        slow = np.flatnonzero(speed < tier["gates"]["minimum_turn_physical_speed_mps"])
        moving = velocity[:slow[0]] if len(slow) else velocity
        direction = np.unwrap(np.arctan2(moving[:, 1], moving[:, 0]))
        turn_deg = float(np.degrees(np.abs(direction - direction[0]).max()))
        outcome = proof["reason"]
        if proof["accepted"]:
            if elapsed >= budget:
                outcome = "TIME_BUDGET"
            elif stop_bound + 2 * protocol["tracking_budget_m"] > tier["runway"]["stop_distance_m"]:
                outcome = "STOP_DISTANCE"
            elif probe[0]["outcome"] != "MEASURED_FORWARD_PROBE":
                outcome = probe[0]["outcome"]
            elif turn_deg < tier["gates"]["minimum_turn_degrees"]:
                outcome = "REFERENCE_TURN_BELOW_SCREEN"
            result["independent_audit"] = proof_audit(space, proof, limits)
        return {**result, "outcome": outcome, "proof": proof, "wall_s": elapsed,
                "reference_heading_change_deg": turn_deg, "stop_displacement_bound_m": stop_bound}
    return {**result, "outcome": "DYNAMIC_BOUND"}


def diagnose_turn(space, row, launch, protocol, tier):
    # A prospective commit would cache the proven straight chord. This scratch
    # map tests its effect without changing history or admitting a live curve.
    scratch = copy(space)
    start, end = np.array(launch["proof"]["controls_enu_m"])[[0, -1]]
    scratch.certified_capsules = [*space.certified_capsules, (start, end)]
    proof = row["proof"]
    curve = CurveSegment(proof["start_s"], proof["duration_s"], proof["controls_enu_m"])
    limits = {"speed_mps": tier["reference_speed_mps"], **tier["reference_dynamics_overrides"]}
    depth, stop_s = proof["spatial_depth"], proof["stop_duration_s"]
    budget = protocol["braking_sight"]["active_planning_budget_s"]
    split = split_runway_proof(scratch, curve, stop_s, limits, depth, 2, time.perf_counter() + budget)
    diagnostic = {"split_proof_at_100ms": split}
    if split["accepted"]:
        diagnostic["split_independent_audits"] = [verify(scratch, piece, limits)
                                                 for piece in split["span_certificates"]]
    whole = certify_family(scratch, curve, stop_s=stop_s, limits=limits, depth=depth, timeout_s=2.)
    diagnostic["whole_proof_at_2s"] = whole
    if whole["accepted"]:
        diagnostic["whole_independent_audit"] = verify(scratch, whole, limits)
    return diagnostic


def runway(start, direction, t):
    rest = SimpleNamespace(position_ref_world_m=start, velocity_ref_world_mps=np.zeros(3),
                           acceleration_ref_world_mps2=np.zeros(3))
    # Exact profile from the accepted 6 m empty-field run.
    return make_curve(rest, t, start + 4 * direction, 7.75)


def replay(manifest, tier, continuous, *, open_control=False, turn_screen=None):
    record = read(manifest)
    assert record["status"] == "COMPLETED" and set(record["accepted_controller_sources"]) == {"ESTIMATED"}
    protocol = record["known_map_protocol"]
    if open_control:
        assert protocol["protocol_id"] == tier["protocol_id"]
    else:
        assert protocol["guarded_forest"]["level"] == 1 and protocol["sensor"]["range_m"] == 4.
    run = tier["runway"]
    protocol["sensor"].update(range_m=run["sensor_range_m"], **run["scan_resolution"])
    front_run = protocol["forward_experiment"]
    front = front_run["settings"]
    front["camera"]["range_m"] = run["sensor_range_m"]
    extension = protocol["mission"]["support_plane_extension_min_m"]
    # World is passed only to sensor generators. Maps see re-rendered packets and estimated poses.
    world = World(protocol["reachable"][0], protocol)
    scan = ScreenedDepth(world, protocol["sensor"], extension)
    camera = LimitedFrontCamera(world, protocol["sensor"], extension, front, free_radius_cap_m=None)
    camera.sensor = ScreenedDepth(world, camera.config, extension)
    space = ScreenedObservedMap(navigator_settings(protocol))
    limits = {"speed_mps": tier["reference_speed_mps"], **tier["reference_dynamics_overrides"]}
    events = list(rows(manifest.with_name("events.jsonl")))
    scans = {round(e["time_s"] * 1000): e for e in events if e["kind"] == "depth_map_update"}
    recorded_scans = ({e["sample_index"]: e for e in rows(manifest.with_name("depth.jsonl"))}
                      if open_control else {})
    fronts = {e["packet"]["sample_index"]: e for e in rows(manifest.with_name("front-depth.jsonl"))}
    starts = {round(e["time_s"] * 1000): np.array(e["start_enu_m"]) for e in events
              if e["kind"] == "certified_local_plan"}
    history = defaultdict(list)
    for event in events:
        if event["kind"] in {"bootstrap_certificate", "mission_corridor", "certified_local_plan",
                             "rolling_plan_committed", "curve_plan_committed"}:
            history[round(event["time_s"] * 1000)].append(event)
    if open_control:
        control_commit = next(e for e in events if e["kind"] == "curve_plan_committed")
        control_index = round(control_commit["time_s"] * 1000)
    end_index = control_index if open_control else max(starts)
    # The straight part of the recorded detour follows y=-2. Keep these
    # spatial hypotheses separate from the truly settled starts above.
    lane = [np.array((x, -2., 2.5)) for x in (-2., -1.5, -1.)]
    result = {"settled": [], "lane_runways": [], "matched_turns": [], "recertified_history": []}
    matched_scan_count = 0
    waiting_launch, waiting_turn = set(range(len(lane))), set(range(len(lane)))
    launches = {}
    previous_frame, pending = None, None
    frame_period = front["period_s"]
    for e in rows(manifest.with_name("estimation.jsonl")):
        i, t = e["sample_index"], e["time_s"]
        if i > end_index:
            break
        if i not in scans and i not in fronts and i not in history and i % 10:
            continue
        step = SimpleNamespace(step_index=i, time_s=t)
        if i in scans or i in fronts:
            # Restore the logged scheduler boundary only for offline sensor replay.
            plant = CommittedState(i, e["truth_state_audit_only"], _COMMITTED_STATE_ORIGIN)
        if i in scans:
            item = scans[i]
            assert item["localization_source"] == "ESTIMATED"
            packet = scan.sample(step, plant)
            assert packet.sequence == item["frame_sequence"]
            if open_control:
                recorded = recorded_scans[i]
                assert all(np.array_equal(getattr(packet, field), recorded[field])
                           for field in ("ranges_m", "free_radius_m", "hit_mask"))
                matched_scan_count += 1
            space.update(packet, estimate_pose(item["position_used_enu_m"], item["attitude_used_wxyz"]),
                         "ESTIMATED")
        if pending and pending[0] <= t + 1e-10:
            previous_frame, pending = pending[1], None
        if i in fronts:
            frame = fronts[i]
            assert frame["source"] == "ESTIMATED" and pending is None
            pose = estimate_pose(frame["position_enu_m"], frame["attitude_wxyz"])
            packet = camera.sample(step, plant)
            assert packet.sequence == frame["packet"]["sequence"]
            pending = (frame["scheduled_release_s"], (packet, pose.position_world_m, pose.rotation_wb))
            assert 0 < pending[0] - t <= frame_period
        if open_control and i == control_index:
            original = control_commit["proof"]
            start, end = np.array(original["controls_enu_m"])[[0, -1]]
            curve = runway(start, (end - start) / 4, t)
            check = screen_runway(space, curve, protocol, tier, limits)
            assert check["outcome"] == "FULL_VOLUME_COVERED", check["outcome"]
            assert check["proof"]["certificate_sha256"] == original["certificate_sha256"]
            return {"identical_packet_count": matched_scan_count,
                    "recertified_history": result["recertified_history"], **check}
        if not open_control and turn_screen is None and i in starts:
            for direction in AXES:
                curve = runway(starts[i], direction, t)
                result["settled"].append({"time_s": t, "start_enu_m": curve.start_m.tolist(),
                                          "end_enu_m": curve.end_m.tolist(),
                                          **screen_runway(space, curve, protocol, tier, limits)})
        for event in history.get(i, ()):
            kind = event["kind"]
            if not event.get("accepted", True):
                continue
            if kind == "bootstrap_certificate":
                accepted, checked = space.bootstrap(protocol["navigation"]), None
            else:
                if kind == "curve_plan_committed":
                    start, end = np.array(event["proof"]["controls_enu_m"])[[0, -1]]
                else:
                    start = np.array(event["start_enu_m"])
                    end = np.array(event.get("end_enu_m", event.get("target_enu_m")))
                accepted, checked = space.certify(start, end, protocol["navigation"]["certificate_subdivision_depth"])
                if accepted:
                    space.spheres.append((end, space.radius))
            result["recertified_history"].append({"time_s": t, "event": kind, "accepted": accepted,
                                                  "checked_cells": checked})
        if open_control or i % 10:
            continue
        position = np.array(e["estimate_state"][:3])
        for index in sorted(waiting_launch):
            start = lane[index]
            error = float(np.linalg.norm(position - start))
            if error <= ANCHOR_TOLERANCE_M:
                curve = runway(start, AXES[0], t)
                launch = {"time_s": t, "pose_gap_m": error, "start_enu_m": start.tolist(),
                          "end_enu_m": curve.end_m.tolist(),
                          **screen_runway(space, curve, protocol, tier, limits)}
                launches[index] = launch
                result["lane_runways"].append(launch)
                waiting_launch.remove(index)
        for index in sorted(waiting_turn):
            fraction = tier["rolling"]["splice_fraction"]
            curve = runway(lane[index], AXES[0], t - 7.75 * fraction)
            ref = curve.evaluate(t)
            error = float(np.linalg.norm(position - ref.position_ref_world_m))
            if error <= ANCHOR_TOLERANCE_M:
                launch = launches.get(index)
                if turn_screen is None:
                    candidates = [screen_turn(space, previous_frame, step, curve, ref, np.array(target),
                                              protocol, tier, continuous, front) for target in TURN_TARGETS]
                else:
                    candidates = turn_screen(space, previous_frame, step, curve, ref,
                                             protocol, tier, continuous, front, launch)
                if turn_screen is None and launch and launch["outcome"] == "FULL_VOLUME_COVERED":
                    for candidate in candidates:
                        if (candidate["outcome"] == "TIME_BUDGET" and "proof" in candidate
                                and candidate["forward"]["outcome"] == "MEASURED_FORWARD_PROBE"
                                and candidate["reference_heading_change_deg"] >= tier["gates"]["minimum_turn_degrees"]):
                            candidate["offline_diagnostic"] = diagnose_turn(space, candidate, launch, protocol, tier)
                result["matched_turns"].append({
                    "time_s": t, "pose_gap_m": error, "runway_start_enu_m": lane[index].tolist(),
                    "historical_estimated_speed_mps": float(np.linalg.norm(e["estimate_state"][3:6])),
                    "candidate_reference_speed_mps": float(np.linalg.norm(ref.velocity_ref_world_mps)),
                    "candidates": candidates,
                })
                waiting_turn.remove(index)
    result["unmatched_launch_indices"] = sorted(waiting_launch)
    result["unmatched_turn_indices"] = sorted(waiting_turn)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--open-control", required=True, type=Path)
    args = parser.parse_args()
    out = args.output_root / ("l1-six-observation-screen-" + uuid.uuid4().hex)
    out.mkdir(parents=True)
    print(out, flush=True)
    inputs = [args.manifest, OPEN, CONTINUOUS, Path(__file__)]
    inputs += [args.open_control]
    for manifest in (args.manifest, args.open_control):
        inputs.extend(manifest.with_name(name) for name in
                      ("estimation.jsonl", "events.jsonl", "front-depth.jsonl", "depth.jsonl"))
    write(out / "inputs.json", {str(path): sha(path) for path in inputs})
    (out / "screen_sparse_speed.py").write_bytes(Path(__file__).read_bytes())
    try:
        tier, settings = read(OPEN), read(CONTINUOUS)["settings"]
        control = replay(args.open_control, tier, settings, open_control=True)
        write(out / "open_control.json", control)
        result = replay(args.manifest, tier, settings)
    except Exception:
        (out / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    write(out / "result.json", result)


if __name__ == "__main__":
    main()
