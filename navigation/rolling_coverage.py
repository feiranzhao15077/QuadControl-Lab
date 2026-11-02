"""Declared seed/layout and denied-extension coverage without changing frozen rolling v1."""

import copy
import json

from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_forest_development import configuration
from navigation.rolling import RollingNavigator
from navigation.rolling_forest import ROOT
from navigation.screened_clearance import MODEL, ScreenedContinuousAudit

SPEC = ROOT / "configs/autonomy/rolling_coverage_v1.json"


class ExtensionProofMap:
    """Fault adapter denies only optional rolling proofs; stopped proofs stay mandatory."""

    def __init__(self, observed):
        self.observed = observed
        self.deny = False

    def __getattr__(self, name):
        return getattr(self.observed, name)

    def certify(self, *args):
        return (False, 0) if self.deny else self.observed.certify(*args)


class DeniedExtensionNavigator(RollingNavigator):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.map = ExtensionProofMap(self.map)

    def _try_roll(self, *args):
        self.map.deny = True
        try:
            return super()._try_roll(*args)
        finally:
            self.map.deny = False


class CoverageMission(ForestMission):
    def __init__(self, task_id):
        spec = json.loads(SPEC.read_text())
        task = next(t for t in spec["tasks"] if t["id"] == task_id)
        _, _, protocol, case = configuration(task["base_case_id"])
        protocol, case = copy.deepcopy((protocol, case))
        protocol["protocol_id"] = spec["protocol_id"]
        protocol["rolling_coverage"] = task
        case["id"] = task_id
        protocol["reachable"] = [case]
        forest, _, _ = forest_configuration(task["level"])
        base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
        super().__init__(forest, protocol, case, True, base)
        old = self.navigator
        navigator = DeniedExtensionNavigator if task.get("deny_extensions") else RollingNavigator
        self.navigator = navigator(old.protocol, case["start_m"], case["goal_m"], old.source,
                                   old.plan.limits, rolling=spec["settings"])
        self.audit = ScreenedContinuousAudit(self.world)
        self.protocol["clearance_audit_execution"] = MODEL
        self._scene(force=True)
