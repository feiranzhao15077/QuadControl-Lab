"""Compose the existing guarded forest flight; rendering never supplies feedback."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration, make_mission

LIVE_CASES = ("forest_l2_medium",)


class LiveAutonomyFlight:
    def __init__(self, case_id: str, *, screened_clearance: bool = False):
        if case_id not in LIVE_CASES:
            raise ValueError("Unsupported live mission")
        self.case_id = case_id
        self.screened_clearance = screened_clearance
        _, _, self.protocol, self.case = configuration(case_id)
        self.configuration_sha256 = hashlib.sha256(
            json.dumps(
                {"case_id": case_id, "protocol": self.protocol, "case": self.case,
                 **({"clearance_execution": "SCREENED_EXACT_CLEARANCE_V1"}
                    if screened_clearance else {})},
                sort_keys=True,
                separators=(",", ":"),
                allow_nan=False,
            ).encode()
        ).hexdigest()

    def run(self, *, on_sample, output_folder: Path) -> dict:
        # Fresh mission/map/coordinator/estimator/controller for every new run.
        protocol, case = copy.deepcopy((self.protocol, self.case))
        try:
            mission = make_mission(protocol, case)
            if self.screened_clearance:
                from navigation.screened_clearance import MODEL, ScreenedContinuousAudit

                mission.audit = ScreenedContinuousAudit(mission.world)
                mission.protocol["clearance_audit_execution"] = MODEL
            return run_scenario(
                self.case_id,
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
