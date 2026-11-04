"""Compose frozen guarded forest cases with the curve coordinator and navigator."""

import json

from navigation.curve_mission import SPEC as CURVE_SPEC
from navigation.curve_mission import CurveCoordinator
from navigation.curve_navigation import CurveNavigator
from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_forest_development import configuration
from navigation.rolling_forest import ROOT
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL
from navigation.screened_clearance import ScreenedContinuousAudit

SPEC = ROOT / "configs/autonomy/curve_coverage_v1.json"


class DeniedCurveNavigator(CurveNavigator):
    def _admit_certified_curve(self, step, proof):
        self.event({"kind": "curve_admission_denied", "time_s": step.time_s,
                    "source": self.source, "proof": proof, "admitted": False})
        return False


def task_configuration(spec, task):
    _, _, protocol, case = configuration(task["base_case_id"])
    case = {**case, "id": task["id"]}
    protocol.update(
        protocol_id=spec["protocol_id"],
        curve_coverage={"task": task, "settings": spec["settings"]},
        reachable=[case],
    )
    return protocol, case


class CurveCoverageMission(ForestMission):
    def __init__(self, spec, task):
        protocol, case = task_configuration(spec, task)
        forest, _, _ = forest_configuration(protocol["guarded_forest"]["level"])
        base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
        super().__init__(forest, protocol, case, True, base)
        old = self.navigator
        navigator = DeniedCurveNavigator if task["deny_curves"] else CurveNavigator
        settings = spec["settings"]
        self.navigator = navigator(old.protocol, case["start_m"], case["goal_m"], old.source,
                                   old.plan.limits, rolling=settings, curve_settings=settings)
        self.audit = ScreenedContinuousAudit(self.world)
        self.protocol["clearance_audit_execution"] = CLEARANCE_MODEL
        self._scene(force=True)

    def reference(self, initial_position, base):
        ground_target = base["ground"]["height_m"] + base["ground"]["leg_height_m"] - .02
        self.coordinator = CurveCoordinator(self.navigator, self.protocol["mission"],
                                             initial_position, ground_target)
        return self.coordinator.reference
