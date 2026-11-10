"""Predeclare location, mass-layout and horizon diagnostics before their results."""
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
p = json.loads((ROOT / "configs/dynamic_allocation.json").read_text(encoding="utf-8"))
p["protocol_id"] = "geometry_position_v1"
p["physical"].update(height_m=0.0, distribution="tip_servo")
settings = p["physical"]["allocator"]
settings.update(horizon_s=.01, multistart=True, tail_seed_fractions=[])
def case(name, vehicle="C", L=.2, h=0., H=.01, **kw):
    physical = dict(length_m=L, height_m=h, allocator=settings | dict(horizon_s=H))
    return dict(id=name, vehicle=vehicle, physical=physical, **kw)
p["cases"] = [
    case("C020_replay", physical_unused=None),
    case("A_H010", vehicle="A"),
    case("C020_H010"),
    case("B006_H010", vehicle="B", L=.06),
    case("C006_H010", L=.06),
    case("C030_H010", L=.30),
    case("C006_Zplus006_H010", L=.06, h=.06),
    case("C006_Zminus006_H010", L=.06, h=-.06),
    case("A_H090", vehicle="A", H=.09),
    case("C020_H090", H=.09),
    case("C006_H090", L=.06, H=.09),
    case("C006_H010_dt_half", L=.06, physics_dt_s=.0005),
]
p["cases"][0].pop("physical_unused")
p["cases"][0]["physical"]["allocator"]["multistart"] = False
p["geometry_scan"] = dict(
    lengths_m=[.04,.06,.08,.10,.14,.20,.30], heights_m=[-.06,0.,.06],
    distributions=["tip_servo","inboard_servo_ideal","inboard_servo_link5g"],
    kappa_additional_m=[.008,.020],
    mass_rule="existing parts; positions are fractions of straight tip vector; tube mass proportional to 3D length; full parallel-axis inertia; servo relocation to20% boom with zero or5g link is an unvalidated hypothesis",
    scope="all rotor axes remain aft of original center; inner candidates may intersect unknown fuselage; no installation claim",
    clearance="127mm tail prop assumption; report coplanar main-diameter upper bound and conservative sphere sufficient clearance for main D=150/200/250mm; body/struts/wakes/swept tilt not modelled",
    static_tests="minimum main thrust to cancel all3 torques per1N reversed tail; maximum inverted upward force atzero moments,4N tail and300W steady propulsion; yaw-free optimistic bound retained separately",
)
p["allocation_method"]["solver"] = "SLSQP; common warm and static-inverse starts for all new A/B/C; exact prior single-start replay separately"
p["allocation_method"]["horizon_s"] = "10ms base,90ms held-demand diagnostic; control always10ms"
p["allocation_method"]["not_claimed"] = "90ms frozen-rate,constant-current-demand model is a horizon sensitivity diagnostic, NOT a future-trajectory MPC or a guaranteed improvement"
p["comparison_baselines"] = ["runs/dynamic_allocation_v1/C_dynamic_P300"]
p["excluded"] += "; fuselage/boom collision, flow interference; no in-flight geometry change"
p["selection"] = "fixed representative geometry cases declared before static scan: old20cm, inner6cm, long30cm, inner+/-6cm height; mass distribution scan remains static only"
with (ROOT / "configs/geometry_position.json").open("x", encoding="utf-8") as f:
    json.dump(p, f, indent=2, ensure_ascii=False)
