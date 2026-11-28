"""Reduce excess aft thrust after the measured forward excursion turns back."""
import numpy as np

from pitch_joint_dwell_turn import JointController, ROOT
from pitch_preposition_throttle import main as run_paired_flights


SPEC = ROOT / "configs/pitch_return_throttle.json"


class ReturnThrottleController(JointController):
    def __init__(self, plant):
        super().__init__(plant)
        self.trigger_s = None

    def command(self, t, x):
        self.x_m, self.vx_mps = x[0], x[3]
        self.sine = np.sin(x[18])
        self.actual_fx = self.p.kt[4] * x[17]**2 * self.sine
        driver, angle, row = super().command(t, x)
        if row["mode"] == "prescribed_pitch":
            row.update(throttle_trigger_s=self.trigger_s, throttle_base_N=self.base,
                       throttle_base_direction_N=self.base_direction, throttle_actual_Fx_N=self.actual_fx)
        return driver, angle, row

    def pitch_tail_thrust(self, t, requested_fx):
        self.base = super().pitch_tail_thrust(t, requested_fx)
        law = self.p.plan["return_throttle"]
        start, end = law["eligible_s"]
        if not start <= t < end:
            return self.base
        if (self.trigger_s is None and self.x_m > 0 and self.vx_mps <= 0
                and self.sine < 0 and self.actual_fx < requested_fx):
            self.trigger_s = t
        if self.trigger_s is None or self.sine >= 0:
            return self.base
        penalty = law["regularization"]
        optimal = (self.sine * requested_fx + penalty * self.base) / (self.sine**2 + penalty)
        target = np.clip(optimal, law["floor_N"], self.base)
        fraction = min(t - self.trigger_s, end - t, law["transition_s"]) / law["transition_s"]
        blend = 0.5 * (1 - np.cos(np.pi * fraction))
        return float(self.base + blend * (target - self.base))

    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        self.base_direction, preview = super().pitch_tail_direction_request(t, x, requested_fx, self.base)
        if tail == self.base:
            return self.base_direction, preview
        # The inherited allocator divides by the selected magnitude to derive its angle.
        return self.base_direction * (tail / self.base), preview


if __name__ == "__main__":
    run_paired_flights(SPEC, ReturnThrottleController, "return_throttle",
                       extra_inputs=("src/pitch_return_throttle.py", "runs/pitch_preposition_throttle_v1/comparison.csv"))
