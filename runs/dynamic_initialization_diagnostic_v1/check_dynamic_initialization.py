"""Post-result, predeclared multistart diagnostic on saved states; no flight rerun."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

from analyze_passive import read_json, write_json

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "quadcontrol_worktree"))
from core.mixer.geometry import rotor_positions_body_m
from core.params import ParamLoader
from experiments.tail_auxiliary.dynamic_allocation import DynamicPlant, HorizonModel
from experiments.tail_auxiliary.passive_comparison import mass_variant
from experiments.tail_auxiliary.powered_tail import PoweredTail

DATA = ROOT / "runs/dynamic_allocation_v1"
OUT = ROOT / "runs/dynamic_initialization_diagnostic_v1"


def main():
    OUT.mkdir(exist_ok=False)
    protocol = read_json(DATA / "protocol.json")
    cases = [f"{v}_dynamic{suffix}" for suffix in ["_P300", "_P200", "_highJ_P300"] for v in "AC"]
    times = np.round(np.arange(2.5, 4.001, .05), 5).tolist()
    condition = dict(
        status="declared_before_diagnostic_results", case_ids=cases, sample_times_s=times,
        seeds="archived solution; bounded inverse of static allocation; archived solution with tail driver at 25%,65%,100% max (zero for A); common feasible reduction",
        changed="initial guesses only; identical objective, horizon, physics, constraints, tolerances",
        material_improvement="objective reduction > max(1e-5,1e-3*old_objective)",
        interpretation="no improvement in this finite test is not a global-optimality proof; no new simulated flight",
    )
    write_json(OUT / "protocol.json", condition)
    base = ParamLoader().load(DATA / "quad_params.yaml")
    summaries = []
    for name in cases:
        cfg = read_json(DATA / name / "conditions.json")
        if cfg["vehicle"] == "A":
            params, cg, positions = base, np.zeros(3), rotor_positions_body_m(base)
        else:
            params, cg, meta = mass_variant(base, protocol["mass_assumptions"], "ground_locked", "nominal", .2)
            positions = np.array(meta["rotor_positions_about_new_CoM_m"])
        plant = DynamicPlant(params, cg, positions, cfg["physical"])
        allocation = [json.loads(l) for l in (DATA / name / "allocation.jsonl").read_text().splitlines()]
        index = {round(r["time_s"], 5): r for r in allocation}
        scale = np.array(plant.cfg["allocator"]["wrench_scales_N_Nm"])
        opts = plant.cfg["allocator"]
        upper = plant.wmax / 1000
        rows = []
        for time in times:
            if time not in index:
                continue
            r = index[time]
            old = np.array(r["old_radps"])
            h = HorizonModel(plant, old, np.array(r["body_rate_radps"]), cfg["physics_dt_s"], cfg["control_dt_s"], 20)
            target = np.array(r["requested_wrench"])
            def objective(x):
                wrench, jac, _, _, _ = h.evaluate(x)
                error = (wrench - target) / scale
                reg = opts["driver_regularization"]
                return float(error @ error + reg * (x @ x)), 2 * (error / scale) @ jac + 2 * reg * x
            selected = np.array(r["driver_radps"]) / 1000
            static, _ = PoweredTail.__call__(plant, target[3:], target[2], params, 20)
            static_target = np.r_[np.sqrt(static.rotor_speed_squared_radps2), np.sqrt(plant.command / plant.kt[4])]
            seeds = [selected, np.clip(old + plant.taus / .03 * (static_target - old), 0, plant.wmax) / 1000]
            for fraction in [.25, .65, 1.0]:
                seed = selected.copy()
                seed[-1] = fraction * upper[-1]
                seeds.append(seed)
            trials = []
            for sid, seed in enumerate(seeds):
                seed = seed.copy()
                for _ in range(100):
                    if h.constraints(seed)[0].min() >= 0:
                        break
                    seed *= .9
                result = minimize(objective, seed, method="SLSQP", jac=True,
                                  bounds=list(zip(np.zeros(5), upper)),
                                  constraints={"type": "ineq", "fun": lambda x: h.constraints(x)[0],
                                               "jac": lambda x: h.constraints(x)[1]},
                                  options={"maxiter": opts["maxiter"], "ftol": opts["ftol"]})
                feasible = bool(h.constraints(result.x)[0].min() >= -1e-8)
                trials.append(dict(seed_id=sid, success=bool(result.success), feasible=feasible,
                                   objective=objective(result.x)[0], driver_radps=(1000*result.x).tolist(),
                                   status=int(result.status)))
            valid = [t for t in trials if t["success"] and t["feasible"]]
            best = min(valid, key=lambda t: t["objective"]) if valid else None
            improvement = r["objective"] - best["objective"] if best else 0.
            rows.append(dict(time_s=time, archived_objective=r["objective"], trials=trials,
                             improvement=improvement,
                             material_improvement=improvement > max(1e-5, .001*r["objective"])))
        write_json(OUT / (name + ".json"), rows)
        summaries.append(dict(id=name, states=len(rows), solves=sum(len(r["trials"]) for r in rows),
                              material_improvements=sum(r["material_improvement"] for r in rows),
                              max_absolute_objective_improvement=max(r["improvement"] for r in rows),
                              unsuccessful_solves=sum(not t["success"] for r in rows for t in r["trials"])))
    write_json(OUT / "summary.json", summaries)
    files = [Path(__file__), ROOT / "quadcontrol_worktree/experiments/tail_auxiliary/dynamic_allocation.py"]
    write_json(OUT / "provenance.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
    (OUT / Path(__file__).name).write_bytes(Path(__file__).read_bytes())
    print(json.dumps(summaries, indent=2))


if __name__ == "__main__":
    main()
