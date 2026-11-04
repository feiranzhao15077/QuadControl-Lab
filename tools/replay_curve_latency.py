"""Reconstruct the exact recorded observation context for M4 planner measurements."""

import cProfile
import copy
import pstats
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import rotation_from_quaternion
from navigation.curve_certificate import CurveSegment, certify_family
from navigation.observed_map import ObservedMap
from navigation.planner import plan_path
from navigation.unknown import navigator_settings
from tools.accept_curve_flight import LIMITS
from tools.accept_rolling import read, rows


def observed_events(path: Path, protocol):
    """Yield each event with the reconstructed observation state before it."""
    space = ObservedMap(navigator_settings(protocol))
    packets = {e["sequence"]: e for e in rows(path.with_name("depth.jsonl"))}
    prior = takeoff_end = None
    visits = {}
    for event in rows(path.with_name("events.jsonl")):
        kind = event["kind"]
        yield event, space, prior, visits
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[event["frame_sequence"]])
            assert event["localization_source"] == "ESTIMATED" and packet.timestamp_s == event["time_s"]
            state = SimpleNamespace(
                position_world_m=np.array(event["position_used_enu_m"]),
                rotation_wb=rotation_from_quaternion(np.array(event["attitude_used_wxyz"])),
            )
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
        elif kind in {"certified_local_plan", "rolling_plan_committed"}:
            start, end = np.array(event["start_enu_m"]), np.array(event["target_enu_m"])
            assert space.certify(start, end, 7)[0]
            space.spheres.append((end, space.radius))
            visits[tuple(end)] = visits.get(tuple(end), 0) + 1
            prior = None
        elif kind == "curve_plan_committed":
            prior = event["proof"]
            start, end = np.array(prior["controls_enu_m"])[[0, -1]]
            space.certified_capsules.append((start.copy(), end.copy()))
            space.spheres.append((end.copy(), space.radius))
            visits[tuple(end)] = visits.get(tuple(end), 0) + 1


def snapshot(path: Path, choose):
    protocol = read(path)["known_map_protocol"]
    for event, space, prior, visits in observed_events(path, protocol):
        if not choose(event):
            continue
        proof = event["proof"]
        assert prior is not None and prior["certificate_sha256"] == event["prior_certificate_sha256"]
        assert proof["map_revision"] == space.revision
        assert proof["frame_sequences"] == [v.packet.sequence for v in space.evidence_views]
        curve = CurveSegment(proof["start_s"], proof["duration_s"], proof["controls_enu_m"])
        return SimpleNamespace(
            space=space, curve=curve, prior=prior, previous_end=np.array(prior["controls_enu_m"][-1]),
            goal=np.array(protocol["reachable"][0]["goal_m"]), planner=protocol["planner"],
            visits=visits, stop_s=proof["stop_duration_s"], depth=proof["spatial_depth"],
            event=event, map_settings=navigator_settings(protocol),
        )
    raise ValueError("Declared proposal was not found")


def run_components(item, space):
    started = time.perf_counter()
    route = plan_path(space, item.previous_end, item.goal, {**item.planner, "timeout_s": 2.})
    route["elapsed_wall_s"] = time.perf_counter() - started
    proof = certify_family(space, item.curve, stop_s=item.stop_s, limits=LIMITS,
                           depth=item.depth, timeout_s=2.)
    return route, proof


def timeout_event(event):
    return (event["kind"] == "active_curve_decision"
            and event.get("proof", {}).get("reason") == "TIME_BUDGET")


def profile(item, output):
    profiler = cProfile.Profile()
    route, proof = profiler.runcall(run_components, item, copy.deepcopy(item.space))
    profiler.dump_stats(str(output))
    stats = pstats.Stats(profiler)
    components = {}
    for name in ("plan_path", "line_free", "intersects", "certify_family", "_covered",
                 "balls_in_view", "cone_support"):
        data = [value for key, value in stats.stats.items() if key[2] == name]
        if data:
            components[name] = {"calls": sum(x[1] for x in data),
                                "cumulative_s": sum(x[3] for x in data)}
    return {"proof_status": proof["reason"], "checked_cells": proof["checked_cells"],
            "expanded": route["expanded"], "profile_total_s": stats.total_tt, "components": components}
