"""Safety trials around the frozen sparse-turn navigator and plant."""

from dataclasses import replace

from navigation.curve_runway_sparse import SparseRunwayTurnNavigator
from navigation.curve_speed import SpeedCurveMission


class SparseSafetyNavigator(SparseRunwayTurnNavigator):
    def _try_roll(self, *args):
        result = super()._try_roll(*args)
        if result == "ACCEPTED" and self.deny_turn:
            return "ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR"
        return result

    def _commit_active_curve(self, step, state, previous, path, curve, proof, charge, budget,
                             prefix, old_charge, decision, started):
        if self.deny_turn:
            self.event({**decision, "kind": "active_curve_decision",
                        "outcome": "ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR", "proof": proof,
                        "retained_certificate_sha256": decision["prior_certificate_sha256"],
                        "budget_after_m": self.executed_reference_length})
            return
        return super()._commit_active_curve(step, state, previous, path, curve, proof, charge,
                                            budget, prefix, old_charge, decision, started)


class SparseSafetyMission(SpeedCurveMission):
    def __init__(self, tier, task, base, continuous, sight):
        if task["layout"] != "sparse":
            raise ValueError("Sparse safety trials require the L1 layout")
        super().__init__(tier, task, base, continuous, sight)
        old = self.navigator
        self.navigator = SparseSafetyNavigator(
            old.protocol, self.case["start_m"], self.case["goal_m"], old.source, old.plan.limits,
            rolling=old.rolling, curve_settings=old.curve_settings, settings=old.continuous,
            stop_s=old.stop_s, role="nominal", front=old.front, sight=old.sight,
            calibration_settings=self.front_camera.config, runway=old.runway, turn=old.turn,
            deny_turn=task.get("deny_turn", False),
        )
        self.navigator.map = old.map
        self.task = task
        self._scene(force=True)

    def transform_depth(self, step, packet):
        if not self.task["inject_stale_depth"]:
            return packet
        if not self.navigator.active_splices:
            return packet
        if self.fault_at is None:
            self.fault_at = self.navigator.plan.current.start_s + self.task["fault_after_active_splice_s"]
        if step.time_s < self.fault_at - 1e-10:
            return packet
        proof = self.navigator.active_curve_proof
        self._injected(step, "STALE_DEPTH_DURING_SPARSE_TURN", {
            "certificate_sha256": proof["certificate_sha256"],
            "curve_start_s": proof["start_s"],
            "scheduled_fault_s": self.fault_at,
        })
        return replace(packet, timestamp_s=packet.timestamp_s - .15)
