"""Separate experimental composition; frozen stopped-navigation missions remain unchanged."""

from __future__ import annotations

import copy
import json
from dataclasses import replace
from pathlib import Path

from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_forest_development import configuration
from navigation.rolling import RollingNavigator
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL
from navigation.screened_clearance import ScreenedContinuousAudit

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/rolling_forest_v1.json"


class RollingForestMission(ForestMission):
    def __init__(self, role):
        spec = json.loads(SPEC.read_text())
        if role not in {"nominal", "stale_depth"}:
            raise ValueError("Unknown rolling development role")
        _, _, protocol, case = configuration(spec["base_case_id"])
        protocol, case = copy.deepcopy((protocol, case))
        protocol["protocol_id"] = spec["protocol_id"]
        protocol["rolling_experiment"] = {"model": spec["model"], "role": role,
                                          "settings": spec["settings"]}
        case["id"] = "rolling-l2-" + role
        protocol["reachable"] = [case]
        forest, _, _ = forest_configuration(2)
        base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
        super().__init__(forest, protocol, case, True, base)
        old = self.navigator
        self.navigator = RollingNavigator(
            old.protocol, case["start_m"], case["goal_m"], old.source, old.plan.limits,
            rolling=spec["settings"],
        )
        self.role = role
        self.fault_at = None
        self.audit = ScreenedContinuousAudit(self.world)
        self.protocol["clearance_audit_execution"] = CLEARANCE_MODEL
        self._scene(force=True)

    def transform_depth(self, step, packet):
        if self.role == "stale_depth" and self.navigator.rolling_commits:
            if self.fault_at is None:
                self.fault_at = step.time_s + self.navigator.rolling["fault_after_roll_s"]
            if step.time_s >= self.fault_at - 1e-10:
                self._injected(step, "STALE_DEPTH_AFTER_ROLLING_COMMIT",
                               {"rolling_commits": self.navigator.rolling_commits})
                return replace(packet, timestamp_s=packet.timestamp_s - .15)
        return packet
