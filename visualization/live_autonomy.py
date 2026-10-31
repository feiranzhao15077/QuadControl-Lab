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
                 mission_task: MissionTask | None = None, source_request_id: str = ""):
        if case_id not in LIVE_CASES:
            raise ValueError("Unsupported live mission")
        self.case_id = case_id
        self.screened_clearance = screened_clearance
        _, _, self.protocol, self.case = configuration(case_id)
        self.operator_task = mission_task
        self.source_request_id = source_request_id
        self.mission = None
        self.task = mission_task or MissionTask((tuple(self.case["goal_m"]),))
        if mission_task is not None:
            self.task = self.validate_task(mission_task.payload())
        self.configuration_sha256 = hashlib.sha256(
            json.dumps(
                {"case_id": case_id, "protocol": self.protocol, "case": self.case,
                 **({"clearance_execution": "SCREENED_EXACT_CLEARANCE_V1"}
                    if screened_clearance else {}),
                 **({"operator_task": self.task.payload()} if mission_task is not None else {})},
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

    def run(self, *, on_sample, output_folder: Path) -> dict:
        # Fresh mission/map/coordinator/estimator/controller for every new run.
        protocol, case = copy.deepcopy((self.protocol, self.case))
        try:
            mission = OperatorMission(protocol, case, self.task, self.source_request_id) \
                if self.operator_task is not None else make_mission(protocol, case)
            self.mission = mission
            if self.screened_clearance:
                from navigation.screened_clearance import MODEL, ScreenedContinuousAudit

                mission.audit = ScreenedContinuousAudit(mission.world)
                mission.protocol["clearance_audit_execution"] = MODEL
            return run_scenario(
                mission.case["id"] if self.operator_task is not None else self.case_id,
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
