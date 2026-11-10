import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
old = json.loads((ROOT / "configs/passive_comparison.json").read_text(encoding="utf-8"))
baseline = old["baseline_protocol"]
cases = [dict(id="off_regression", tail=dict(tail_cap_N=0))]
cases += [
    dict(id=f"tilt{angle}_nominal", tail=dict(tilt_deg=angle)) for angle in [0, 90, 180]
]
for angle in [0, 180]:
    cases.append(
        dict(id=f"tilt{angle}_main60ms", motor_lag_s=0.06, tail=dict(tilt_deg=angle))
    )
cases += [
    dict(id="tilt180_long", inverted_dwell_s=0.5, tail=dict(tilt_deg=180)),
    dict(id="tilt180_fast", flip_s=0.25, motor_lag_s=0.06, tail=dict(tilt_deg=180)),
    dict(id="tilt180_tail90ms", tail=dict(tilt_deg=180, tail_lag_s=0.09)),
    dict(id="tilt180_dt_half", physics_dt_s=0.0005, tail=dict(tilt_deg=180)),
]
protocol = dict(
    protocol_id="powered_fixed_tail_v1",
    review="Astra: fixed geometry; torque direction first, force L1 second, minimal tail thrust third",
    baseline_protocol=baseline,
    mass_assumptions=old["mass_assumptions"],
    cases=cases,
    tail=dict(
        length_m=0.2, tilt_deg=0, spin=1, kappa_m=0.012, tail_cap_N=4.0, tail_lag_s=0.03
    ),
    parameters="research assumptions: fixed angle, cap, kappa and motor lag; mass budget reused, not hardware measurements",
    fairness="same controllers/gains/reference/acceptance and 20N MAIN cap; additional tail actuator has 4N cap, no claim of equal electrical power",
    allocation="maximize lambda in [0,1] with tau=lambda*tau_requested, then minimize |Fx|+|Fz-Fz_requested|, then minimize tail thrust within 1e-9N of optimum",
    force_request="same original mg*max(Rzz,0) maneuver policy; not an inverted height-hold controller",
    initial_state="tail OFF and main hover trim; no free tail pre-spin",
    power_policy="log original four-main Qomega only; tail electrical below first manufacturer row unknown; no total energy/efficiency conclusions",
    omitted="all rotor gyros/spin inertia, aero interference, prop/structure drag, supply limits, tilt motion, moving structure and sensor errors",
    validation=dict(
        off_max_state_difference=1e-8,
        dt_max_position_m=0.03,
        dt_max_attitude_deg=0.3,
        dt_max_rate_radps=0.1,
    ),
    sources=[
        "https://docs.px4.io/v1.14/en/concept/control_allocation",
        "https://docs.scipy.org/doc/scipy/reference/optimize.linprog-highs.html",
    ],
)
with (ROOT / "configs/powered_fixed_tail.json").open("x", encoding="utf-8") as file:
    json.dump(protocol, file, ensure_ascii=False, indent=2)
print(f"Frozen {len(cases)} cases before simulation")
