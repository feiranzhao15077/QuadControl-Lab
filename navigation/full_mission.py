"""Full mission composition. Truth owners are confined to sensor generation/audit."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from navigation.depth import FiniteFovDepthSensor
from navigation.mission import MissionCoordinator, MissionTerminated
from navigation.unknown import ROOT, ObservedMission

PROTOCOL = ROOT / "configs/autonomy/phase6_mission.json"


def configuration():
    protocol = json.loads(PROTOCOL.read_text())
    for name, key in (
        ("phase2_truth_navigation.json", "base_protocol_sha256"),
        ("phase3_estimated_navigation.json", "estimated_protocol_sha256"),
        ("phase4_known_map.json", "known_map_protocol_sha256"),
        ("phase5_observed_map.json", "observed_map_protocol_sha256"),
    ):
        if hashlib.sha256((PROTOCOL.parent / name).read_bytes()).hexdigest() != protocol[key]:
            raise ValueError("Full mission dependency protocol changed")
    return protocol


class SupportPlaneFilteredDepth(FiniteFovDepthSensor):
    def __init__(self, world, settings, extension):
        # The known flat support plane is a semantic prior. All obstacle boxes,
        # including floor-touching boxes, retain their original measured geometry.
        sensor_domain = SimpleNamespace(
            low=(*world.low[:2], extension), high=world.high, boxes=world.boxes
        )
        super().__init__(sensor_domain, settings)

    def sample(self, step, committed):
        return replace(super().sample(step, committed), source=self.settings["source"])


class FullMission(ObservedMission):
    def __init__(self, case, protocol, estimated, base, fault=None):
        super().__init__(case, protocol, estimated, base)
        # The inherited Phase 5 timeout case is airborne. Full missions retain
        # the normal certificate budget until the first cruise planning attempt.
        if fault == "planning_timeout":
            self.navigator.protocol["planner"] = copy.deepcopy(protocol["planner"])
        self.scenario.update(start_on_ground=True, land=True)
        self.depth_sensor = SupportPlaneFilteredDepth(
            self.world, protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
        )
        self.base = base
        self.fault = fault
        self.coordinator = None
        self.command_sequence = 0
        self.fault_injected = False

    @property
    def done(self):
        return self.coordinator.done

    @property
    def mission_state(self):
        return self.coordinator.state

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - 0.02
        self.coordinator = MissionCoordinator(
            self.navigator, self.protocol["mission"], initial_position, ground_target, self.fault
        )
        return self.coordinator.reference

    def open(self, path, event):
        super().open(path, event)
        self.coordinator.event = event
        event(
            {
                "kind": "mission_initialized",
                "state": "READY",
                "time_s": 0.0,
                "sensor_source": self.protocol["sensor"]["source"],
                "support_plane_m": self.protocol["sensor"]["known_support_plane_m"],
                "fault_case": self.fault,
                "prior_obstacle_map": "ABSENT",
            }
        )

    def sample_depth(self, step, committed):
        trigger = self.coordinator.trigger(step)
        stride = round(self.protocol["mission"]["command_period_s"] / 0.001)
        if step.step_index % stride == 0 and not (self.fault == "command_disconnect" and trigger):
            self.coordinator.receive_lease(
                step, self.command_sequence, step.time_s, "SIMULATED_MISSION_COMMAND_SESSION"
            )
            self.command_sequence += 1
        if self.coordinator.failure:
            return
        super().sample_depth(step, committed)

    def transform_depth(self, step, packet):
        if self.fault == "depth_stale" and self.coordinator.trigger(step):
            self._injected(step, "STALE_DEPTH_TIMESTAMP", {"sequence": packet.sequence})
            return replace(packet, timestamp_s=packet.timestamp_s - 0.15)
        return packet

    def _injected(self, step, kind, context=None):
        if not self.fault_injected:
            self.coordinator.event(
                {
                    "kind": "mission_fault_injection",
                    "time_s": step.time_s,
                    "fault": self.fault,
                    "mechanism": kind,
                    "context": context or {},
                }
            )
            self.fault_injected = True

    def transform_observation(self, step, observation):
        if self.fault == "localization_stale" and self.coordinator.trigger(step):
            self._injected(step, "CONTROL_OBSERVATION_TIMESTAMP_MINUS_0_1_S")
            return replace(observation, timestamp=observation.timestamp - 0.1)
        return observation

    def observation_failed(self, step, observation, error):
        self.coordinator.terminate(
            step,
            str(error),
            {
                "observed_timestamp_s": getattr(observation, "timestamp", None),
                "observation_source": str(getattr(observation, "source", None)),
                "gate": type(error).__name__,
            },
        )

    def control(self, step, state, source):
        if self.fault == "planning_timeout" and self.coordinator.cruising:
            self.navigator.protocol["planner"]["timeout_s"] = 0.0
            self._injected(step, "ZERO_PLANNING_TIME_BUDGET")
        if self.fault == "command_disconnect" and self.coordinator.trigger(step):
            self._injected(step, "MISSION_COMMAND_HEARTBEAT_DROPOUT")
        self.coordinator.control(step, state, source)
        failure = self.coordinator.failure
        if (
            failure
            and failure["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
            and self.audit.braking is None
        ):
            settings = self.protocol["mission"]
            self.audit.braking = {
                "brake_start_s": failure["time_s"],
                "stop_speed_mps": settings["stop_speed_mps"],
                "stop_dwell_s": settings["stop_dwell_s"],
                "maximum_distance_m": settings["stop_distance_m"],
                "stop_deadline_from_brake_s": settings["stop_deadline_s"],
            }

    def transform_reference(self, step, reference):
        if self.fault == "control_saturation" and self.coordinator.trigger(step):
            self._injected(step, "REFERENCE_ACCELERATION_STRESS_INPUT", {"z_mps2": 2.0})
            return replace(
                reference,
                acceleration_ref_world_mps2=reference.acceleration_ref_world_mps2
                + np.array([0.0, 0.0, 2.0]),
            )
        return reference

    def startup_command(self, step, params):
        from navigation.takeoff import startup_command

        settings = self.protocol["mission"].get("takeoff_startup")
        if settings is None or self.coordinator.state != "TAKEOFF":
            return None
        return startup_command(
            settings,
            step.time_s - self.coordinator.entered,
            params.body.mass_kg,
            params.environment.gravity_mps2,
        )

    def saturation(self, step, duration, outer_status, allocation):
        if duration >= self.protocol["mission"]["saturation_deadline_s"] - 1e-10:
            self.coordinator.terminate(
                step,
                "CONTROL_SATURATION",
                {
                    "duration_s": duration,
                    "outer_flags": [flag.value for flag in outer_status.saturated],
                    "requested_wrench": allocation.requested_wrench.as_vector().tolist(),
                    "allocation_alpha": allocation.alpha,
                    "uncommitted_candidate_rotor_command_radps2": (
                        allocation.rotor_speed_squared_radps2.tolist()
                    ),
                },
            )

    def landed(self, step):
        self.coordinator.landed(step)

    def finish(self):
        if self.coordinator.failure:
            if not self.coordinator.done:
                raise MissionTerminated("FAULT_RESPONSE_INCOMPLETE")
            raise MissionTerminated(self.coordinator.failure["reason"])
        if self.coordinator.state != "COMPLETED":
            raise MissionTerminated("FULL_MISSION_INCOMPLETE")
        super().finish()

    def report(self):
        return {
            **super().report(),
            "mission": self.coordinator.report() if self.coordinator else None,
        }


def run_case(case_id, estimated=False, output_root=None):
    from navigation.benchmark import run_scenario

    protocol = configuration()
    case = copy.deepcopy(protocol["reachable"][0])
    fault = next((row for row in protocol["fault_cases"] if row["id"] == case_id), None)
    if fault:
        if fault.get("estimated_only") and not estimated:
            raise ValueError("Localization-stale case requires ESTIMATED feedback")
        case["id"] = case_id
        if case_id == "no_path":
            case.update(copy.deepcopy(protocol["no_path_world"]))
    elif case_id != case["id"]:
        raise ValueError("Unknown frozen mission case")
    base = json.loads((PROTOCOL.parent / "phase2_truth_navigation.json").read_text())
    mission = FullMission(case, protocol, estimated, base, case_id if fault else None)
    folder = (output_root or ROOT / "results/autonomy/phase6") / (
        "mission-case-" + uuid.uuid4().hex
    )
    folder.mkdir(parents=True)
    result = None
    try:
        result = run_scenario(case["id"], estimated=estimated, mission=mission, output_root=folder)
    except BaseException as error:
        (folder / "exception.json").write_text(
            json.dumps({"error": repr(error), "traceback": traceback.format_exc()}, indent=2)
        )
    manifests = list(folder.glob("*-nav-*/manifest.json"))
    if len(manifests) != 1:
        raise RuntimeError("Full mission did not produce one plant manifest")
    manifest = json.loads(manifests[0].read_text())
    result = {
        "case_id": case_id,
        "feedback_source": "ESTIMATED" if estimated else "IDEAL_BENCHMARK",
        "status": manifest["status"],
        "reason": manifest["reason"],
        "manifest": str(manifests[0]),
        "metrics": manifest["metrics"],
        "expected_failure": bool(fault and fault["expected"] in manifest["reason"]),
        "mission": mission.coordinator.report(),
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="full_observed_detour")
    parser.add_argument("--estimated", action="store_true")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    result = run_case(args.scenario, args.estimated, args.output_root)
    if result["status"] != "COMPLETED" and not result["expected_failure"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
