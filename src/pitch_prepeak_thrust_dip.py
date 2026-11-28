"""Shed positive tail thrust briefly before the slow hinge is needed for braking."""
from math import cos, pi

from pitch_joint_dwell_turn import ROOT
from pitch_preposition_throttle import main as run_paired_flights
from pitch_return_throttle import ReturnThrottleController


SPEC = ROOT / "configs/pitch_prepeak_thrust_dip.json"


def thrust_reduction(t, law):
    start, end = law["window_s"]
    if t <= start or t >= end:
        return 0.
    phase = (t - start) / (end - start)
    return law["peak_reduction_N"] * 0.5 * (1 - cos(2*pi*phase))


class PrepeakThrustController(ReturnThrottleController):
    def pitch_tail_thrust(self, t, requested_fx):
        baseline = super().pitch_tail_thrust(t, requested_fx)
        return baseline - thrust_reduction(t, self.p.plan["prepeak_thrust_dip"])


if __name__ == "__main__":
    run_paired_flights(SPEC, PrepeakThrustController, "prepeak_thrust_dip",
                       extra_inputs=("src/pitch_prepeak_thrust_dip.py", "runs/pitch_return_throttle_v1/comparison.csv"))
