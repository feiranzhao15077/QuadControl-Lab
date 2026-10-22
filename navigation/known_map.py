"""Known-map mission preparation; planning failures never enter the physical runner."""

from __future__ import annotations

import copy
import hashlib
import json
import uuid
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from controllers.reference import PositionReference
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import ReferencePlan
from navigation.world import ContinuousAudit, World
from visualization.journal import RunJournal

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "configs/autonomy/phase4_known_map.json"


def configuration():
    protocol = json.loads(PROTOCOL.read_text())
    for file, key in (
        ("phase2_truth_navigation.json", "base_protocol_sha256"),
        ("phase3_estimated_navigation.json", "estimated_protocol_sha256"),
    ):
        if hashlib.sha256((PROTOCOL.parent / file).read_bytes()).hexdigest() != protocol[key]:
            raise ValueError("Known-map base protocol hash mismatch")
    return protocol


@dataclass(frozen=True)
class SpeedSegment:
    start_s: float
    duration_s: float
    start_m: np.ndarray
    initial_speed: float
    final_speed: float
    phase: str = "NAVIGATE"

    @property
    def end_s(self):
        return self.start_s + self.duration_s

    @property
    def end_m(self):
        return self.evaluate(self.end_s).position_ref_world_m

    def evaluate(self, time_s):
        u = float(np.clip((time_s - self.start_s) / self.duration_s, 0, 1))
        change = self.final_speed - self.initial_speed
        s = 10 * u**3 - 15 * u**4 + 6 * u**5
        integral = 2.5 * u**4 - 3 * u**5 + u**6
        position = self.start_m.copy()
        position[0] += self.duration_s * (self.initial_speed * u + change * integral)
        return PositionReference(
            position_ref_world_m=position,
            yaw_ref_rad=0.0,
            velocity_ref_world_mps=np.array([self.initial_speed + change * s, 0.0, 0.0]),
            acceleration_ref_world_mps2=np.array(
                [change * 30 * u**2 * (1 - u) ** 2 / self.duration_s, 0.0, 0.0]
            ),
        )

    def jerk(self, time_s):
        u = float(np.clip((time_s - self.start_s) / self.duration_s, 0, 1))
        return abs(
            (self.final_speed - self.initial_speed)
            * 60
            * u
            * (1 - 3 * u + 2 * u * u)
            / self.duration_s**2
        )


class BrakingPlan(ReferencePlan):
    def __init__(self, initial_position, protocol, braking):
        self.segments, self.arrivals = [], []
        self.position, self.time, self.protocol = initial_position.copy(), 0.0, protocol
        speed = braking["target_speed_mps"]
        self.add(self.position, 1.0, "HOVER")
        for duration, first, last in (
            (braking["ramp_s"], 0.0, speed),
            (braking["cruise_s"], speed, speed),
            (braking["reaction_s"], speed, speed),
            (braking.get("deceleration_s", braking["ramp_s"]), speed, 0.0),
        ):
            segment = SpeedSegment(self.time, duration, self.position.copy(), first, last)
            self.segments.append(segment)
            self.position, self.time = segment.end_m, segment.end_s
        self.add(self.position, braking["hold_s"], "HOVER")
        self.arrivals.append((self.time, self.position.copy()))


@dataclass
class KnownMapMission:
    scenario: dict
    world: World
    planning: dict
    protocol: dict
    world_json: str
    world_sha256: str
    audit: ContinuousAudit
    braking: dict | None = None

    def reference(self, initial_position, base):
        if self.braking:
            return BrakingPlan(initial_position, base, self.braking)
        plan = ReferencePlan(self.scenario, base, initial_position)
        for segment in plan.segments:
            if not self.world.line_free(
                segment.start_m,
                segment.end_m,
                ground_leg=segment.phase in {"READY", "TAKEOFF", "LAND"},
            ):
                raise PlanningRejected("REFERENCE_BLOCKED")
        return plan


def prepare(case, protocol, *, braking=False):
    world = World(case, protocol)
    planning = plan_path(
        world,
        case["start_m"],
        case["goal_m"],
        {
            **protocol["planner"],
            **({"timeout_s": case["timeout_s"]} if "timeout_s" in case else {}),
        },
    )
    points = planning["points_enu_m"]
    scene, digest = world.payload(points)
    ground = case.get("takeoff_land", False)
    scenario = {
        "id": case["id"],
        "initial_position_m": [*case["start_m"]],
        "initial_velocity_mps": [0.0, 0.0, 0.0],
        "start_on_ground": ground,
        "waypoints_m": points if ground else points[1:],
        "hold_s": protocol["hold_s"],
        "land": ground,
    }
    settings = None
    if braking:
        settings = {
            **protocol["braking"],
            "brake_start_s": 1.0 + protocol["braking"]["ramp_s"] + protocol["braking"]["cruise_s"],
        }
        # This diagnostic's analytic stop is distinct from the unused lattice goal.
        brake_plan = BrakingPlan(np.array(case["start_m"]), {}, settings)
        points = [case["start_m"], brake_plan.position.tolist()]
        scene, digest = world.payload(points)
    return KnownMapMission(
        scenario,
        world,
        planning,
        protocol,
        scene,
        digest,
        ContinuousAudit(world, settings),
        settings,
    )


def run_case(case_id, *, estimated=False, output_root=None):
    from navigation.benchmark import run_scenario

    protocol = configuration()
    output_root = output_root or ROOT / "results/autonomy/phase4"
    case = next((row for row in protocol["reachable"] if row["id"] == case_id), None)
    rejection = next((row for row in protocol["rejections"] if row["id"] == case_id), None)
    if rejection:
        template = next(row for row in protocol["reachable"] if row["id"] == rejection["template"])
        case = {**copy.deepcopy(template), **rejection}
    braking = case_id == "braking_reserve"
    if braking:
        case = {
            "id": case_id,
            "start_m": [-5.0, -5.0, 2.0],
            "goal_m": [-4.0, -5.0, 2.0],
            "obstacles": [],
        }
    if case is None:
        raise ValueError("Unknown frozen known-map case")
    journal = RunJournal(
        root=ROOT,
        output_root=output_root,
        run_id="known-map-" + uuid.uuid4().hex,
        mode="KNOWN_MAP_PREFLIGHT",
    )
    journal.manifest.update(
        protocol=protocol,
        protocol_sha256=hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        case=case,
        feedback_source="ESTIMATED" if estimated else "IDEAL_BENCHMARK",
        expected_rejection=rejection["expected"] if rejection else None,
        plant_started=False,
    )
    try:
        mission = prepare(case, protocol, braking=braking)
        (journal.path / "world.json").write_text(mission.world_json, encoding="utf-8")
        (journal.path / "planning.json").write_text(json.dumps(mission.planning, indent=2))
        # A preflight failure, including unsafe takeoff/landing, must precede arming.
        base = json.loads((PROTOCOL.parent / "phase2_truth_navigation.json").read_text())
        initial = np.array(mission.scenario["initial_position_m"])
        if mission.scenario["start_on_ground"]:
            initial[2] = base["ground"]["leg_height_m"]
        mission.reference(initial, base)
        if rejection:
            raise RuntimeError("Frozen rejection case unexpectedly admitted a path")
        journal.manifest.update(plant_started=True, planning=mission.planning)
        result = run_scenario(
            case_id, estimated=estimated, mission=mission, output_root=journal.path / "flight"
        )
        journal.manifest["flight"] = result
        journal.finish(result["status"], result["reason"])
        return {
            "case_id": case_id,
            "feedback_source": "ESTIMATED" if estimated else "IDEAL_BENCHMARK",
            "status": result["status"],
            "planning_manifest": str(journal.path / "manifest.json"),
            "planning": mission.planning,
            "flight": result,
            "continuous_audit": mission.audit.report(),
        }
    except PlanningRejected as error:
        journal.event(
            {"kind": "planning_rejected", "reason": error.reason, "expanded": error.expanded}
        )
        journal.finish("FAILED", error.reason)
        return {
            "case_id": case_id,
            "status": "PLAN_REJECTED",
            "reason": error.reason,
            "expected_rejection": bool(rejection and error.reason == rejection["expected"]),
            "manifest": str(journal.path / "manifest.json"),
            "plant_started": False,
        }
    except BaseException as error:
        journal.finish("FAILED", repr(error))
        raise


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="block_detour")
    parser.add_argument("--estimated", action="store_true")
    args = parser.parse_args()
    result = run_case(args.scenario, estimated=args.estimated)
    print(json.dumps(result), flush=True)
    if result["status"] != "COMPLETED" and not result.get("expected_rejection"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
