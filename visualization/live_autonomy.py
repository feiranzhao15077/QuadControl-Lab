"""Compose the existing guarded forest flight; rendering never supplies feedback."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration, make_mission
from navigation.operator_task import (
    AUTHORITY,
    DISPLAY_SCHEMA,
    MissionTask,
    OperatorMission,
    validate_task,
)

LIVE_CASES = ("forest_l2_medium",)


class LiveAutonomyFlight:
    def __init__(self, case_id: str, *, screened_clearance: bool = False,
                 mission_task: MissionTask | None = None, source_request_id: str = "",
                 rolling_straight: bool = False, rolling_curve: bool = False):
        if case_id not in LIVE_CASES:
            raise ValueError("Unsupported live mission")
        self.case_id = case_id
        self.rolling_straight = rolling_straight
        self.rolling_curve = rolling_curve
        if rolling_straight and rolling_curve:
            raise ValueError("Choose a single rolling mode")
        if (rolling_straight or rolling_curve) and mission_task is not None:
            raise ValueError("Rolling mode currently supports the preset route only")
        self.screened_clearance = screened_clearance or rolling_straight or rolling_curve
        _, _, self.protocol, self.case = configuration(case_id)
        self.operator_task = mission_task
        self.source_request_id = source_request_id
        self.mission = None
        self._display_segment = None
        self._display_reference = None
        self.task = mission_task or MissionTask((tuple(self.case["goal_m"]),))
        if mission_task is not None:
            self.task = self.validate_task(mission_task.payload())
        self.configuration_sha256 = hashlib.sha256(
            json.dumps(
                {"case_id": case_id, "protocol": self.protocol, "case": self.case,
                 **({"clearance_execution": "SCREENED_EXACT_CLEARANCE_V1"}
                    if self.screened_clearance else {}),
                 **({"operator_task": self.task.payload()} if mission_task is not None else {}),
                 **({"rolling_model": "OBSERVED_COLLINEAR_C2_ROLLING_V1"}
                    if rolling_straight else {}),
                 **({"rolling_model": "OBSERVED_CURVED_ROLLING_EXPERIMENT_V1"}
                    if rolling_curve else {})},
                sort_keys=True,
                separators=(",", ":"),
                allow_nan=False,
            ).encode()
        ).hexdigest()

    def validate_task(self, payload):
        return validate_task(
            payload, start=self.case["start_m"],
            height=self.protocol["navigation"]["cruise_height_m"],
            grid=self.protocol["planner"]["grid_m"],
            path_limit=self.protocol["navigation"]["maximum_executed_path_m"],
        )

    def task_display(self, editable):
        coordinator = self.mission.coordinator if self.mission is not None else None
        reached = len(coordinator.reached) if coordinator is not None \
            and hasattr(coordinator, "reached") else int(
                coordinator is not None and coordinator.nav.status == "COMPLETED"
            )
        return {
            "schema": DISPLAY_SCHEMA, "authority": AUTHORITY,
            "sha256": self.task.sha256, "source_request_id": self.source_request_id,
            "source": "OPERATOR_PRESTART" if self.operator_task is not None else "DEFAULT_PRESET",
            "editable": editable, "waypoints": self.task.payload()["waypoints"],
            "target_index": getattr(coordinator, "target_index", 0),
            "completed_count": reached,
            "admission": "SANITY_ONLY_ROUTE_AND_TAKEOFF_STILL_REQUIRE_OBSERVED_CERTIFICATION",
        }

    def rolling_display(self, sim_time_s):
        from navigation.rolling import MODEL, RollingSegment

        if self.rolling_curve:
            return self.curve_display(sim_time_s)
        nav = self.mission.navigator if self.mission is not None else None
        segment = nav.plan.at(sim_time_s)[0] if nav is not None else None
        return {
            "schema": "quadcontrol.rolling-display.v1", "model": MODEL,
            "authority": "REFERENCE_PLANNING_ONLY", "preset_only": True,
            "attempts": nav.rolling_attempts if nav is not None else 0,
            "commits": nav.rolling_commits if nav is not None else 0,
            "reference_speed_mps": .15,
            "status": "INITIALIZING" if segment is None else "ROLLING_SEGMENT"
            if isinstance(segment, RollingSegment) else "STOP_TO_STOP_SEGMENT"
            if segment.phase == "NAVIGATE" else "HOLD_OR_VERTICAL",
        }

    def curve_display(self, sim_time_s):
        from navigation.curve_certificate import CurveSegment
        from navigation.curve_navigation import MODEL
        from navigation.rolling import RollingSegment

        nav = self.mission.navigator if self.mission is not None else None
        coordinator = self.mission.coordinator if self.mission is not None else None
        segment = coordinator.reference.at(sim_time_s)[0] if coordinator is not None else None
        status = "INITIALIZING" if segment is None else "HOLD_OR_VERTICAL"
        reference = None
        if segment is not None and segment.phase == "NAVIGATE":
            curve = isinstance(segment, CurveSegment)
            status = ("CURVE_SEGMENT" if curve else "ROLLING_SEGMENT"
                      if isinstance(segment, RollingSegment) else "STOP_TO_STOP_SEGMENT")
            if segment is not self._display_segment:
                self._display_segment = segment
                self._display_reference = {
                    "start_s": segment.start_s, "duration_s": segment.duration_s,
                    "certificate_sha256": nav.active_curve_proof["certificate_sha256"] if curve else "",
                    "points_enu_m": [
                        float(component)
                        for i in range(25)
                        for component in segment.evaluate(
                            segment.start_s + segment.duration_s * i / 24
                        ).position_ref_world_m
                    ],
                }
            reference = self._display_reference
        curves = nav.curve_commits if nav is not None else 0
        commits = nav.rolling_commits if nav is not None else 0
        return {
            "schema": "quadcontrol.rolling-display.v2", "model": MODEL,
            "authority": "REFERENCE_PLANNING_ONLY", "preset_only": True,
            "attempts": nav.rolling_attempts if nav is not None else 0,
            "commits": commits, "curve_commits": curves, "straight_commits": commits - curves,
            "reference_speed_mps": .15, "status": status, "selected_reference": reference,
        }

    def run(self, *, on_sample, output_folder: Path) -> dict:
        # Fresh mission/map/coordinator/estimator/controller for every new run.
        protocol, case = copy.deepcopy((self.protocol, self.case))
        try:
            if self.rolling_curve:
                from navigation.curve_mission import CurveMission

                mission = CurveMission("nominal")
            elif self.rolling_straight:
                from navigation.rolling_forest import RollingForestMission

                mission = RollingForestMission("nominal")
            else:
                mission = OperatorMission(protocol, case, self.task, self.source_request_id) \
                    if self.operator_task is not None else make_mission(protocol, case)
            self.mission = mission
            if self.screened_clearance:
                from navigation.screened_clearance import MODEL, ScreenedContinuousAudit

                mission.audit = ScreenedContinuousAudit(mission.world)
                mission.protocol["clearance_audit_execution"] = MODEL
            return run_scenario(
                mission.case["id"] if self.operator_task is not None or self.rolling_straight
                or self.rolling_curve
                else self.case_id,
                estimated=True,
                mission=mission,
                output_root=output_folder,
                measurement_noise=protocol["measurement_noise"],
                on_sample=on_sample,
            )
        except Exception as error:
            # The formal runner preserves its own failure before propagating.
            # Keep the display service alive, holding the last committed state.
            paths = list(output_folder.glob("*-nav-*/manifest.json"))
            result = {"status": "FAILED", "reason": repr(error), "manifest": None}
            if len(paths) == 1:
                manifest = json.loads(paths[0].read_text(encoding="utf-8"))
                result.update(
                    status="FAILED", reason=manifest["reason"], manifest=str(paths[0])
                )
            return result
