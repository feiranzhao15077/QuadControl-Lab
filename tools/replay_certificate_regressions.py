"""Replay recorded observations with V2; never step the plant or edit old results."""

import argparse
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import rotation_from_quaternion
from navigation.observed_map import ObservedMap
from navigation.online import ObservedNavigator
from navigation.reference import Segment
from navigation.unknown import ROOT


def replay(record):
    path = Path(record["physical_manifest"])
    m = json.loads(path.read_text())
    p = m["mission_protocol"]
    spec = json.loads((ROOT / "configs/autonomy/phase7_certificate_development.json").read_text())
    p["navigation"].update(spec["navigation_overrides"])
    case = p["reachable"][0]
    mapping = ObservedMap(p)
    nav = ObservedNavigator(
        p,
        case["start_m"],
        case["goal_m"],
        m["observation_source"],
        {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
    )
    nav.map = mapping
    packets = {
        p["sequence"]: p
        for p in map(json.loads, (path.parent / "depth.jsonl").read_text().splitlines())
    }
    bootstrapped = False
    last_target = np.array(case["start_m"])
    events = []
    nav.event = events.append
    for event in map(json.loads, (path.parent / "events.jsonl").read_text().splitlines()):
        kind = event["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[event["frame_sequence"]])
            state = SimpleNamespace(
                position_world_m=np.array(event["position_used_enu_m"]),
                rotation_wb=rotation_from_quaternion(np.array(event["attitude_used_wxyz"])),
            )
            new = mapping.update(packet, state, event["localization_source"])
            assert {tuple(v) for v in new} == {tuple(v) for v in event["new_voxels"]}
        elif kind == "mission_corridor":
            if not bootstrapped:
                assert mapping.bootstrap(p["navigation"])
                bootstrapped = True
            began = time.perf_counter()
            accepted, nodes = mapping.certify(event["start_enu_m"], event["end_enu_m"], 7)
            elapsed = time.perf_counter() - began
            if not event["accepted"]:
                return {
                    "case_id": record["case_id"],
                    "original_reason": record["reason"],
                    "recorded_gate_resolved": accepted and elapsed <= p["planner"]["timeout_s"],
                    "certificate_accepted": accepted,
                    "nodes": nodes,
                    "wall_s": elapsed,
                }
            assert accepted
        elif kind == "mission_transition" and event.get("reason") == "TAKEOFF_REFERENCE_COMPLETE":
            mapping.spheres.append((np.array(case["start_m"]), mapping.radius))
        elif kind == "certified_local_plan":
            assert mapping.certify(event["start_enu_m"], event["target_enu_m"], 7)[0]
            last_target = np.array(event["target_enu_m"])
            mapping.spheres.append((last_target, mapping.radius))
            key = tuple(last_target)
            nav.visits[key] = nav.visits.get(key, 0) + 1
        elif kind == "local_plan_wait" and event["failed_scans"] == 3:
            nav.plan.hold = Segment(0.0, 450.0, last_target, last_target, "HOVER")
            began = time.perf_counter()
            nav._replan(SimpleNamespace(time_s=event["time_s"]), last_target, state)
            return {
                "case_id": record["case_id"],
                "original_reason": record["reason"],
                "recorded_gate_resolved": nav.plans > 0,
                "wall_s": time.perf_counter() - began,
                "decision_events": events,
            }
    raise ValueError("No failure checkpoint found")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnosis", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    baseline = json.loads(args.diagnosis.read_text(encoding="utf-8"))
    result = {
        "scope": "DEVELOPMENT_RECORDED_CHECKPOINTS_ONLY; NOT_COMPLETE_FLIGHTS_OR_G7",
        "baseline_diagnosis": str(args.diagnosis.resolve()),
        "results": [],
    }
    for row in baseline["cases"]:
        item = replay(row)
        result["results"].append(item)
        print(json.dumps(item), flush=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)


if __name__ == "__main__":
    main()
