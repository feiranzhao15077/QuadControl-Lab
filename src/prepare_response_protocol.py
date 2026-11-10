import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
old = json.loads((ROOT / "configs/powered_fixed_tail.json").read_text(encoding="utf-8"))
reference = json.loads(
    (ROOT / "configs/parameter_review.json").read_text(encoding="utf-8")
)["curve_rows"][0]
kt = reference["thrust_gf"] * 0.00980665 / (reference["rpm"] * 2 * math.pi / 60) ** 2
physical = dict(
    length_m=0.2,
    tilt_deg=180,
    spin=1,
    kappa_m=0.012,
    tail_cap_N=4.0,
    tail_lag_s=0.09,
    tail_kT=kt,
    main_J_kgm2=5e-6,
    tail_J_kgm2=5e-6,
    main_eta=0.8,
    tail_eta=0.75,
    power_cap_W=300.0,
    include_momentum=True,
    compensate_response=True,
    reference_tau_s=0.03,
)
zero = dict(main_J_kgm2=0.0, tail_J_kgm2=0.0, include_momentum=False, power_cap_W=None)
cases = [
    dict(id="B_replay", vehicle="B", physical=zero | dict(compensate_response=False)),
    dict(
        id="C_slow_static_J0",
        vehicle="C",
        physical=zero | dict(compensate_response=False),
    ),
    dict(id="C_slow_comp_J0", vehicle="C", physical=zero),
]
for vehicle in "ABC":
    cases.append(
        dict(
            id=f"{vehicle}_all60_comp_J0",
            vehicle=vehicle,
            motor_lag_s=0.06,
            physical=zero | dict(tail_lag_s=0.06),
        )
    )
for vehicle in "ABC":
    cases.append(dict(id=f"{vehicle}_full_P300", vehicle=vehicle))
cases.append(
    dict(id="C_full_static_P300", vehicle="C", physical=dict(compensate_response=False))
)
for cap in [200.0, 400.0]:
    for vehicle in "AC":
        cases.append(
            dict(
                id=f"{vehicle}_full_P{int(cap)}",
                vehicle=vehicle,
                physical=dict(power_cap_W=cap),
            )
        )
for vehicle in "AC":
    cases.append(
        dict(
            id=f"{vehicle}_highJ_P300",
            vehicle=vehicle,
            physical=dict(main_J_kgm2=15e-6, tail_J_kgm2=15e-6),
        )
    )
cases.append(dict(id="C_full_P300_dt_half", vehicle="C", physics_dt_s=0.0005))
p = dict(
    protocol_id="response_momentum_power_v1",
    baseline_protocol=old["baseline_protocol"],
    mass_assumptions=old["mass_assumptions"],
    physical=physical,
    cases=cases,
    source_classification="User: single aft rotor, acrobatics, simulation only. Original: four-rotor params and gains. Hypotheses: all new J, eta, power ceilings, constant kT extrapolation, response reference tau.",
    tail_kT_derivation=dict(
        reference=reference,
        kT_N_per_radps2=kt,
        warning="single static manufacturer point; low-thrust quadratic continuation is an unvalidated model assumption",
    ),
    compensation="driver=clip(omega+tau_actual/tau_reference*(steady_target-omega)); rescale main driver if sum(kT*driver^2)>20N; desired allocation and original feedback unchanged; clipping is logged, not claimed exactly compensated",
    momentum="H=sum(s*J*Omega*d); tau_extra=-dH_body/dt-omega_body cross H; midpoint H and per-step deltaH; all main and tail rotors included",
    inertia_policy="hold existing complete-aircraft locked inertia constant while varying relative-spin J; no additional mass/geometry or servo motion; this is a sensitivity assumption",
    power_model="sum(max(0,kQ*omega_new^3+delta(0.5*J*omega^2)/dt)/eta); no regenerative credit; excludes electronics, battery voltage and motor copper dynamics",
    power_governor="when demand exceeds common cap, interpolate from zero-drive coasting to requested speeds, largest feasible common fraction; applies physically to A/B/C each step",
    rotor_inertia_range_basis="5e-6 to15e-6 kg*m^2 are declared sensitivity samples, not measured bounds; a 4g 0.0635m-radius thin uniform blade gives m*r^2/3 ~5.38e-6 before motor contribution",
    validation=dict(
        regression_position_m=1e-7,
        dt_position_m=0.04,
        dt_attitude_deg=0.4,
        dt_rate_radps=0.15,
        power_slack_W=1e-6,
    ),
    sources=[
        "https://ethz.ch/content/dam/ethz/special-interest/mavt/robotics-n-intelligent-systems/rsl-dam/documents/RobotDynamics2017/10-RotorcraftControl.pdf"
    ],
    excluded="dynamic tilt/folding/extension, wake interference, sensor errors, no claim of calibrated battery efficiency",
)
with (ROOT / "configs/response_momentum_power.json").open("x", encoding="utf-8") as f:
    json.dump(p, f, ensure_ascii=False, indent=2)
print(len(cases), "cases declared")
