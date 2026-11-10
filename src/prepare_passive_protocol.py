"""Freeze tail-OFF comparison conditions before simulations; no overwriting."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
target = ROOT / "configs/passive_comparison.json"
baseline = json.loads(
    (ROOT / "configs/baseline_maneuver.json").read_text(encoding="utf-8")
)
assumptions = json.loads(
    (ROOT / "configs/parameter_review.json").read_text(encoding="utf-8")
)["assumptions"]
baseline["cases"].append(
    dict(id="nominal_dt_half", physics_dt_s=0.0005, motor_lag_s=0.03)
)
variants = [dict(id="baseline_replay", kind="baseline", case_ids=["nominal"])]
for kind in ["ground_locked", "inflight_active"]:
    for budget in ["low", "nominal", "high"]:
        cases = ["nominal"]
        if kind == "ground_locked" and budget == "nominal":
            cases = [
                "hover_check",
                "nominal",
                "motor_lag_60ms",
                "long_inversion",
                "fast_rotation_stress",
                "nominal_dt_half",
            ]
        variants.append(
            dict(
                id=f"{kind}_{budget}_L020",
                kind=kind,
                budget=budget,
                length_m=0.2,
                case_ids=cases,
            )
        )
variants.append(
    dict(
        id="ground_locked_nominal_L030",
        kind="ground_locked",
        budget="nominal",
        length_m=0.3,
        case_ids=["nominal"],
    )
)
protocol = dict(
    protocol_id="passive_tail_comparison_v1",
    user_requirement="single aft auxiliary rotor, large attitudes/transient inversion, simulation only",
    stage="A/B only: original vehicle versus tail assembly OFF; powered-tail allocation awaits Astra review",
    control_fairness="same original gains, reference schedule and acceptance; updated known mass/inertia for controller and CG-correct mixer; trimmed initial hover",
    mass_assumptions=assumptions,
    baseline_protocol=baseline,
    variants=variants,
    exclusions=[
        "no extra aerodynamic drag from OFF propeller/structure",
        "no component self inertia except uniform tube and wire",
        "no rotor gyro or actuator power",
        "no battery model or matched electrical ceiling",
        "no movement of extension/folding/tilt",
    ],
    numerical_diagnostic=dict(
        declared_before_running=True,
        max_position_difference_m=0.03,
        max_attitude_difference_deg=0.25,
        max_body_rate_difference_radps=0.1,
        compare="ground_locked_nominal_L020 nominal 1ms vs nominal_dt_half 0.5ms, matched control sample times",
    ),
    baseline_regression=dict(
        max_position_difference_m=1e-7, max_attitude_difference_deg=1e-4
    ),
    result_policy="preserve every scheduled run, including failures; no retuning gains or acceptance to change outcomes",
)
with target.open("x", encoding="utf-8") as file:
    json.dump(protocol, file, ensure_ascii=False, indent=2, allow_nan=False)
print(
    json.dumps(
        dict(
            path=str(target),
            variants=len(variants),
            simulations=sum(len(v["case_ids"]) for v in variants),
        )
    )
)
