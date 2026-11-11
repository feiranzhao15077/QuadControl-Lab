"""Materialize the predeclared nine flights after frozen-input validation."""
from copy import deepcopy
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
validation=json.loads((ROOT/"runs/allocator_robustness_offline_v1/validation.json").read_text())
assert validation["closed_loop_gate_passed"]
old=json.loads((ROOT/"configs/motion_boundary_roll360.json").read_text())
for batch,level,dt in [("medium","medium",.001),("hard","hard",.001),("half","hard",.0005)]:
    p=deepcopy(old)
    p["protocol_id"]=f"allocator_robustness_{batch}_v1"
    p["physical"]["allocator"]["numerics"]=dict(normalize_objective=True,scaled_ftol=1e-11)
    p["cases"]=[deepcopy(c) for c in old["cases"] if c["motion"]["level"]==level]
    for c in p["cases"]:
        c["id"]=f"robust_{level}_{c['vehicle']}"+("_dt_half" if batch=="half" else "")
        c["physics_dt_s"]=dt
    p["study_scope"]="Numerical allocator-only repair; inherited plant, maneuvers, limits, feedback and acceptance; no tail benefit presumed"
    p["allocation_method"]["solver"]="same2-start SLSQP; objective divided by max(1,weighted target norm squared); scaled ftol1e-11,maxiter60"
    p["allocation_method"]["failure"]="certified feasible callback/final candidates retained; radial final repair preserves original physical constraints; minimum original objective across seeds and usable candidates; convergence flag separate"
    p["allocation_method"]["unchanged"]="physical dynamics, horizons, weights, control gains, reference and acceptance; Euler physics step varied only for declared pair"
    p["comparison_baselines"]=["runs/motion_boundary_roll360_v1","runs/motion_boundary_roll_step_v1","runs/motion_boundary_roll_B_step_v1"]
    p["numerical_review_plan"]="configs/allocator_robustness_plan.json"
    with (ROOT/f"configs/allocator_robustness_{batch}.json").open("x",encoding="utf-8") as f:json.dump(p,f,ensure_ascii=False,indent=2)
