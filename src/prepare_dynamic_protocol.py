"""Freeze comparisons before inspecting maneuver outcomes."""
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
p = json.loads((ROOT / "configs/response_momentum_power.json").read_text(encoding="utf-8"))
p["protocol_id"] = "dynamic_allocation_v1"
p["physical"]["compensate_response"] = False
p["physical"]["allocator"] = dict(
    wrench_scales_N_Nm=[1.0, 1.0, 1.0, 0.02, 0.02, 0.01],
    driver_regularization=1e-4, maxiter=60, ftol=1e-9,
    integral_torque_tolerance_Nm=0.005,
)
p["baseline_protocol"].pop("cases", None)
p["baseline_protocol"]["scope"] = "same maneuver and feedback gains; one-interval predictive allocation"
p["cases"] = [dict(id=f"{v}_dynamic_P{cap}", vehicle=v, physical=dict(power_cap_W=float(cap)))
              for cap in [300, 200] for v in "ABC"]
for v in "AC":
    p["cases"].append(dict(id=f"{v}_dynamic_highJ_P300", vehicle=v,
                          physical=dict(main_J_kgm2=15e-6, tail_J_kgm2=15e-6)))
for name in ["C_dynamic_P200", "C_dynamic_highJ_P300"]:
    c = copy.deepcopy(next(c for c in p["cases"] if c["id"] == name))
    c.update(id=name + "_dt_half", physics_dt_s=0.0005)
    p["cases"].append(c)
p["allocation_method"] = {
    "horizon_s": 0.01, "driver_hold": "constant for one control interval",
    "prediction": "exact discrete lag over physical steps; body angular velocity frozen for gyro",
    "objective": "sum(((average predicted 6-axis wrench - request)/scales)^2) + 1e-4*sum((driver/1000)^2)",
    "priority": "soft weighted torque preference, not lexicographic or globally optimal",
    "constraints": "speed bounds, 20N main driver collective, joint electric budget at EVERY predicted physical step with 1e-5W headroom",
    "solver": "SLSQP, analytic gradients, previous driver warm start; common settings A/B/C",
    "failure": "reject unsuccessful/infeasible solve, use logged reduced warm start; physical governor remains active",
    "feedback": "experiment-only rate integral gate from previous predicted torque residual <=0.005Nm per axis; original alpha/SA-3 logic unused in this subclass",
    "unchanged": "position controller/gains/antiwindup, reference, acceptance, actual plant, locked tail180",
    "not_claimed": "trajectory MPC, global optimum, hardware feasibility, realtime execution",
}
p["compensation"] = "replaced by constrained direct driver prediction; all physical motor lags unchanged"
p["comparison_baselines"] = ["runs/response_momentum_power_v2", "runs/low_power_mass_ablation_v1"]
p["sources"] += [
    "https://arxiv.org/html/2412.16107v1",
    "https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/concept/control_allocation.md",
]
for filename, protocol in [("dynamic_allocation.json", p)]:
    with (ROOT / "configs" / filename).open("x", encoding="utf-8") as f:
        json.dump(protocol, f, indent=2, ensure_ascii=False)
smoke = copy.deepcopy(p)
smoke["protocol_id"] = "dynamic_allocation_hover_diagnostic_v1"
smoke["cases"] = [dict(id=f"{v}_hover", vehicle=v, hover_only=True, duration_s=0.4) for v in "AC"]
with (ROOT / "configs/dynamic_hover_diagnostic.json").open("x", encoding="utf-8") as f:
    json.dump(smoke, f, indent=2, ensure_ascii=False)
