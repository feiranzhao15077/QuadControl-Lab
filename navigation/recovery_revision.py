"""Opt-in corrections for certified stopping, coarse planning and secondary faults."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT, run_scenario
from navigation.forest import canonical
from navigation.mission import StopSegment
from navigation.observed_map import ObservedMap
from navigation.online import NavigationRejected
from navigation.recovery_holdout import configuration as holdout_configuration
from navigation.recovery_landing import RecoveryLandingCoordinator, RecoveryLandingMission
from navigation.reference import Segment
from navigation.world import intersects, segment_box_distance

SPEC = ROOT / "configs/autonomy/recovery_revision_v1.json"
OBSTACLE_SPEC = ROOT / "configs/autonomy/recovery_revision_obstacle_v1.json"


def specification_path(case_id):
    return OBSTACLE_SPEC if case_id == "blocked_descent_after_navigation" else SPEC


class EuclideanObservedMap(ObservedMap):
    """Coarse search uses the same Euclidean envelope as final volume certification."""

    def line_free(self, start, end):
        return (
            self.flight_inside(start)
            and self.flight_inside(end)
            and not any(
                intersects(start, end, box, self.inflation)
                and segment_box_distance(start, end, box) <= self.inflation
                for box in self.boxes
            )
        )


def certified_stop(t, duration, original, reference, certificate):
    """Prefer the original stop; near an endpoint retain its certified deceleration tail.

    De Casteljau splitting preserves position, velocity and acceleration exactly.
    The right-hand control hull is a convex subset of the original admitted line.
    No endpoint is clipped, and no certificate tolerance is enlarged.
    """
    stop = StopSegment.from_reference(t, duration, reference)
    if stop.inside_certificate(*certificate):
        return stop, "ORIGINAL_TWO_SECOND_STOP"
    remaining = original.end_s - t
    u = (t - original.start_s) / original.duration_s
    if original.phase != "NAVIGATE" or not 0 < remaining <= duration or not 0.5 <= u < 1:
        raise NavigationRejected("STOP_OUTSIDE_PRIOR_CERTIFICATE")
    points = np.array([original.start_m] * 3 + [original.end_m] * 3, dtype=float)
    right = [points[-1].copy()]
    while len(points) > 1:
        points = (1 - u) * points[:-1] + u * points[1:]
        right.append(points[-1].copy())
    tail = StopSegment(t, remaining, np.array(right[::-1]))
    if not tail.inside_certificate(*certificate):
        raise NavigationRejected("STOP_TAIL_OUTSIDE_PRIOR_CERTIFICATE")
    return tail, "CERTIFIED_ORIGINAL_DECELERATION_TAIL"


class RevisedLandingCoordinator(RecoveryLandingCoordinator):
    def begin_stop(self, step, state, reason):
        original, reference = self.reference.at(step.time_s)
        if self.state not in {"NAVIGATE", "REPLAN", "HOVER"}:
            self.terminate(step, reason + ": STOP_STATE_UNSUPPORTED")
        try:
            stop, policy = certified_stop(
                step.time_s,
                self.settings["stop_duration_s"],
                original,
                reference,
                self.last_certificate,
            )
        except NavigationRejected as error:
            self.terminate(step, reason + ": " + str(error))
        self.failure = {
            "reason": reason,
            "time_s": step.time_s,
            "step_index": step.step_index,
            "policy": "CERTIFIED_STOP_HOVER_THEN_TERMINATE",
            "position_used_enu_m": state.position_world_m.tolist(),
            "velocity_used_enu_mps": state.velocity_world_mps.tolist(),
            "source": self.source,
            "stop_control_points_enu_m": stop.points.tolist(),
            "certificate_start_enu_m": self.last_certificate[0].tolist(),
            "certificate_end_enu_m": self.last_certificate[1].tolist(),
            "stop_curve_policy": policy,
            "stop_duration_s": stop.duration_s,
            "original_reference_segment": {
                "start_s": original.start_s,
                "duration_s": original.duration_s,
                "start_m": original.start_m.tolist(),
                "end_m": original.end_m.tolist(),
                "phase": original.phase,
            },
        }
        self.event({"kind": "mission_fault", **self.failure})
        self.nav.pending = None
        self.segment = stop
        self.hold = Segment(
            stop.end_s, self.reference.time, stop.end_m.copy(), stop.end_m.copy(), "HOVER"
        )
        self.settled = 0.0
        self.stable_since_s = None
        self.transition("HOVER", step.time_s, "BRAKING_INSIDE_PRIOR_CERTIFICATE")


class RevisedLandingMission(RecoveryLandingMission):
    def __init__(self, *args):
        super().__init__(*args)
        self.navigator.map = EuclideanObservedMap(self.navigator.protocol)
        self.prior_fault_injected = False

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - 0.02
        self.coordinator = RevisedLandingCoordinator(
            self.navigator,
            self.protocol["mission"],
            initial_position,
            ground_target,
            self.fault,
            emergency_settings=self.protocol["recovery_landing"],
        )
        return self.coordinator.reference

    def navigation_recovery_event(self, event):
        failure = self.coordinator.failure
        if failure is None:
            return super().navigation_recovery_event(event)
        if (
            self.pending_recovery is not None
            or "position_failover" in failure
            or self.coordinator.state not in {"HOVER", "LAND"}
        ):
            raise NavigationRejected("DUPLICATE_OR_UNSUPPORTED_POSITION_FAILOVER")
        failure["position_failover"] = copy.deepcopy(event)
        self.coordinator.event(
            {
                "kind": "position_failover_during_recovery",
                "time_s": event["time_s"],
                "prior_failure_reason": failure["reason"],
                "state": self.coordinator.state,
                "reference_action": "CONTINUE_EXISTING_CERTIFIED_RECOVERY",
            }
        )
        # If still hovering, scan admission must use a new stable period after
        # source change. A LAND segment already has a static full-volume proof.
        if self.coordinator.state == "HOVER":
            self.coordinator.stable_since_s = None
            self.coordinator.settled = 0.0

    def control(self, step, state, source):
        when = self.protocol["recovery_landing_task"].get("prior_recovery_start_s")
        if when is not None and not self.prior_fault_injected and step.time_s >= when - 1e-12:
            if self.coordinator.state != "NAVIGATE" or self.coordinator.failure is not None:
                self.coordinator.terminate(step, "DECLARED_PRIOR_FAULT_STATE_MISMATCH")
            self.coordinator.begin_stop(step, state, "SIMULATED_PRIOR_RECOVERY_FAULT")
            self.prior_fault_injected = True
        super().control(step, state, source)


def configuration(case_id):
    spec_path = specification_path(case_id)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Recovery revision dependency changed: {name}")
    task = next(t for t in spec["tasks"] if t["id"] == case_id)
    _, _, protocol, _, _ = holdout_configuration("holdout_1_40")
    forest = copy.deepcopy(next(s for s in spec["scenes"] if s["id"] == task["scene_id"]))
    if task["blocked_landing"]:
        forest["obstacles"].append(copy.deepcopy(spec["blocked_landing_obstacle"]))
    geometry = [{k: b[k] for k in ("id", "min_enu_m", "max_enu_m")} for b in forest["obstacles"]]
    forest["geometry_sha256"] = hashlib.sha256(canonical(geometry).encode()).hexdigest()
    case = {k: copy.deepcopy(forest[k]) for k in ("id", "start_m", "goal_m", "obstacles")}
    protocol.update(
        protocol_id=spec["protocol_id"],
        reachable=[case],
        forest_spec_sha256=hashlib.sha256(canonical(forest).encode()).hexdigest(),
        recovery_landing_task=copy.deepcopy(task),
        recovery_revision=copy.deepcopy(spec["models"]),
        recovery_revision_protocol_sha256=hashlib.sha256(spec_path.read_bytes()).hexdigest(),
    )
    protocol["position_transport"]["start_s"] = task["primary_dropout_start_s"]
    protocol["measurement_noise"]["seed"] = task["noise_seed"]
    protocol["position_recovery"]["backup_seed"] = task["backup_seed"]
    protocol["position_recovery"]["backup_dropout_start_s"] = task["backup_dropout_start_s"]
    protocol["guarded_forest"]["geometry_sha256"] = forest["geometry_sha256"]
    protocol["independent_landing_scene_id"] = forest["id"]
    # No coordinate rounding: invalid configurations fail before plant creation.
    low = np.array(protocol["world_min_enu_m"])
    grid = protocol["planner"]["grid_m"]
    for key in ("start_m", "goal_m"):
        point = np.array(case[key])
        if not np.allclose(low + np.round((point - low) / grid) * grid, point, rtol=0, atol=1e-10):
            raise ValueError("Recovery revision input is off the planning lattice")
    return spec, task, protocol, case, forest


def run_case(case_id, output_root):
    spec, task, protocol, case, forest = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RevisedLandingMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("revision-case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    result_path = folder / "result.json"
    result_path.write_text(json.dumps({"case_id": case_id, "status": "RUNNING"}, indent=2))
    try:
        run_scenario(
            case_id,
            estimated=True,
            mission=mission,
            output_root=folder / "flight",
            measurement_noise=protocol["measurement_noise"],
        )
    except Exception as error:
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        error_text = repr(error)
    else:
        error_text = None
    paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Expected exactly one revision flight manifest")
    manifest = json.loads(paths[0].read_text(encoding="utf-8"))
    result = {
        "case_id": case_id,
        "expectation": task["expectation"],
        "status": manifest["status"],
        "reason": manifest["reason"],
        "exception": error_text,
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(specification_path(case_id).read_bytes()).hexdigest(),
        "scope": spec["scope"],
    }
    result_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({"result": str(result_path), **result}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run_case(args.case, args.output_root)


if __name__ == "__main__":
    main()
