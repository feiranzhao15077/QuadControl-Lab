"""Certified emergency landing after an explicitly validated position failover."""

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
from navigation.forest import configuration as forest_configuration
from navigation.mission import MissionCoordinator
from navigation.online import NavigationRejected
from navigation.recovery_development import RecoveryForestMission
from navigation.recovery_development import configuration as recovery_configuration
from navigation.unknown import ObservedMission
from navigation.world import ContinuousAudit

SPEC = ROOT / "configs/autonomy/recovery_landing_v1.json"


def fresh_stable_scan(mapping, now_s, stable_since_s, maximum_age_s, expected_views):
    """Require one post-settling scan of every configured view and roll angle."""
    if stable_since_s is None:
        return None
    views = list(mapping.evidence_views)
    if len(views) != expected_views:
        return None
    keys = {(view.packet.view_index, view.packet.scan_roll_rad) for view in views}
    if len(keys) != expected_views:
        return None
    times = [view.packet.timestamp_s for view in views]
    if any(
        t < stable_since_s - 1e-10 or not 0 <= now_s - t <= maximum_age_s + 1e-10 for t in times
    ):
        return None
    return [
        {
            "sequence": view.packet.sequence,
            "time_s": view.packet.timestamp_s,
            "view_index": view.packet.view_index,
            "scan_roll_rad": view.packet.scan_roll_rad,
        }
        for view in views
    ]


class LandingAudit(ContinuousAudit):
    """Stop measuring braking displacement once the separate descent starts."""

    def __init__(self, world):
        super().__init__(world)
        self.braking_end_s = None

    def committed(self, step, vector, dt):
        if self.braking is None or self.braking_end_s is None or step * dt < self.braking_end_s:
            return super().committed(step, vector, dt)
        braking = self.braking
        try:
            self.braking = None
            return super().committed(step, vector, dt)
        finally:
            self.braking = braking


class RecoveryLandingCoordinator(MissionCoordinator):
    """Keep the mission failed while carrying out a certified emergency landing."""

    def __init__(self, *args, emergency_settings):
        super().__init__(*args)
        self.emergency_settings = emergency_settings
        self.stable_since_s = None

    def terminate(self, step, reason, context=None):
        if self.failure is not None:
            self.failure["terminal_reason"] = reason
            self.failure["terminal_time_s"] = step.time_s
        super().terminate(step, reason, context)

    def control(self, step, state, source):
        if self.failure is None:
            return super().control(step, state, source)
        if source != self.source:
            self.terminate(step, "LOCALIZATION_SOURCE_REJECTED")
        self.last_accepted = {
            "timestamp_s": step.time_s,
            "source": source,
            "position_enu_m": state.position_world_m.tolist(),
            "velocity_enu_mps": state.velocity_world_mps.tolist(),
        }
        try:
            if (
                self.last_lease is None
                or step.time_s - self.last_lease > self.settings["command_timeout_s"] + 1e-10
            ):
                raise NavigationRejected("COMMAND_LEASE_EXPIRED")
            self.nav.ingest(step, state, source)
        except (NavigationRejected, ValueError) as error:
            self.terminate(step, str(error))
        if self.state == "LAND":
            if step.time_s > self.segment.end_s + self.settings["landing_guard_s"]:
                self.terminate(step, "EMERGENCY_LANDING_GUARD_TIMEOUT")
            return
        if self.state != "HOVER":
            self.terminate(step, "EMERGENCY_STATE_UNSUPPORTED")
        reference = self.hold.evaluate(step.time_s)
        settled = (
            step.time_s >= self.segment.end_s
            and np.linalg.norm(state.velocity_world_mps) <= self.settings["stop_speed_mps"]
            and np.linalg.norm(state.position_world_m - reference.position_ref_world_m)
            <= self.nav.settings["settled_error_m"]
        )
        if settled:
            self.settled += 0.01
            if self.stable_since_s is None:
                self.stable_since_s = step.time_s
        else:
            self.settled = 0.0
            self.stable_since_s = None
        if step.time_s - self.failure["time_s"] > self.emergency_settings["scan_deadline_s"]:
            self.terminate(step, "EMERGENCY_SCAN_SETTLE_TIMEOUT")
        ready = (
            step.time_s >= self.segment.end_s + self.settings["stop_hold_s"] - 1e-10
            and self.settled >= self.settings["stop_dwell_s"]
        )
        if not ready:
            return
        scan = fresh_stable_scan(
            self.nav.map,
            step.time_s,
            self.stable_since_s,
            self.emergency_settings["maximum_scan_age_s"],
            self.emergency_settings["required_view_count"],
        )
        if scan is None:
            return
        self.failure["hover_verified_at_s"] = step.time_s
        self.event(
            {
                "kind": "emergency_landing_scan",
                "time_s": step.time_s,
                "stable_since_s": self.stable_since_s,
                "source": source,
                "views": scan,
            }
        )
        start = self.hold.end_m.copy()
        target = start.copy()
        target[2] = self.ground_target
        self._certify(step, start, target, "EMERGENCY_LAND")
        self.failure["policy"] = "CERTIFIED_STOP_SCAN_LAND_THEN_FAILED"
        self.failure["landing_started_at_s"] = step.time_s
        self._move(step, target, "LAND")

    def landed(self, step):
        if self.state == "LAND" and self.failure:
            self.failure["landing_finished_at_s"] = step.time_s
            self.transition("FAILED", step.time_s, "EMERGENCY_LANDING_FINISHED")
        else:
            super().landed(step)


class RecoveryLandingMission(RecoveryForestMission):
    def __init__(self, *args):
        super().__init__(*args)
        self.audit = LandingAudit(self.world)
        self.depth_drop_logged = False

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - 0.02
        self.coordinator = RecoveryLandingCoordinator(
            self.navigator,
            self.protocol["mission"],
            initial_position,
            ground_target,
            self.fault,
            emergency_settings=self.protocol["recovery_landing"],
        )
        return self.coordinator.reference

    def sample_depth(self, step, committed):
        if self.coordinator.failure is None:
            return super().sample_depth(step, committed)
        stride = round(self.protocol["mission"]["command_period_s"] / 0.001)
        if step.step_index % stride == 0:
            self.coordinator.receive_lease(
                step, self.command_sequence, step.time_s, "SIMULATED_MISSION_COMMAND_SESSION"
            )
            self.command_sequence += 1
        drop_s = self.protocol["recovery_landing_task"]["depth_dropout_start_s"]
        if drop_s is not None and step.time_s >= drop_s - 1e-12:
            if not self.depth_drop_logged:
                self.coordinator.event({"kind": "emergency_depth_dropout", "time_s": step.time_s})
                self.depth_drop_logged = True
            return
        ObservedMission.sample_depth(self, step, committed)

    def control(self, step, state, source):
        before = self.coordinator.state
        super().control(step, state, source)
        if before == "HOVER" and self.coordinator.state == "LAND":
            self.audit.braking_end_s = step.time_s


def configuration(case_id):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Recovery landing dependency changed: {name}")
    task = next((row for row in spec["tasks"] if row["id"] == case_id), None)
    if task is None:
        raise ValueError("Unknown frozen recovery landing case")
    _, _, protocol, case = recovery_configuration(task["base_recovery_case"])
    protocol["protocol_id"] = spec["protocol_id"]
    protocol["position_recovery"]["backup_dropout_start_s"] = task["backup_dropout_start_s"]
    protocol["recovery_landing"] = dict(spec["recovery_landing"])
    protocol["recovery_landing_task"] = dict(task)
    protocol["recovery_landing_protocol_sha256"] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    forest, _, _ = forest_configuration(2)
    if task["blocked_landing"]:
        obstacle = copy.deepcopy(spec["blocked_landing_obstacle"])
        case = copy.deepcopy(case)
        forest = copy.deepcopy(forest)
        case["obstacles"].append(obstacle)
        forest["obstacles"].append(obstacle)
        geometry = [
            {k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in forest["obstacles"]
        ]
        forest["geometry_sha256"] = hashlib.sha256(canonical(geometry).encode()).hexdigest()
        protocol["reachable"] = [case]
        protocol["recovery_landing_geometry_sha256"] = forest["geometry_sha256"]
    return spec, task, protocol, case, forest


def run_case(case_id, output_root):
    spec, task, protocol, case, forest = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RecoveryLandingMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("landing-case-" + uuid.uuid4().hex)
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
        raise RuntimeError("Expected exactly one landing flight manifest")
    manifest = json.loads(paths[0].read_text(encoding="utf-8"))
    result = {
        "case_id": case_id,
        "expectation": task["expectation"],
        "status": manifest["status"],
        "reason": manifest["reason"],
        "exception": error_text,
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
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
