"""Declare roll convergence gates and bounded pitch protocols, before results."""
from copy import deepcopy
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
read=lambda p:json.loads(p.read_text(encoding="utf-8"))
roll=read(ROOT/"configs/allocator_robustness_hard.json")
pitch=read(ROOT/"configs/motion_boundary_pitch_reversal.json")
plan=read(ROOT/"configs/focused_pitch_plan.json")


def save(p,name):
    p["protocol_id"]=name+"_v1"
    p["study_scope"]="Bounded numerical accuracy and pitch benefit decision; configs/focused_pitch_plan.json"
    p["physical"]["allocator"]["numerics"]=dict(normalize_objective=True,scaled_ftol=1e-11)
    p["integration_scheme"]=plan["numerical_scheme"]
    p["allocation_method"]["prediction"]="exact held-driver exponential; midpoint aero and rotor H; exact delta H; step-average midpoint electrical ledger"
    p["allocation_method"]["solver"]="robust scaled objective and certified feasible candidate retention; two starts,maxiter60,scaled ftol1e-11"
    p["allocation_method"]["failure"]="retain best certified progress; physical driver-reduction governor and explicit infeasible-anchor failure"
    p["allocation_method"]["unchanged"]="physical parameter assumptions,control gains,reference force policy,objective weights and acceptance; numerical discretization changed explicitly"
    with (ROOT/f"configs/{name}.json").open("x",encoding="utf-8") as f:json.dump(p,f,ensure_ascii=False,indent=2)


for batch,dt in [("base",.001),("half",.0005)]:
    p=deepcopy(roll)
    for c in p["cases"]:c["id"]=f"midpoint_roll_{c['vehicle']}_{batch}";c["physics_dt_s"]=dt
    save(p,f"midpoint_roll_{batch}")
for batch in ["slow","middle","fast","reverse","half"]:
    p=deepcopy(pitch);p["cases"]=[]
    i={"slow":0,"middle":1,"fast":2,"reverse":1,"half":1}[batch]
    times=plan["pitch"]["positive_durations_s"][i]
    for v in "ABC":
        c=deepcopy(next(c for c in pitch["cases"] if c["vehicle"]==v))
        c["id"]=f"focused_pitch_{batch}_{v}";c["physics_dt_s"]=.0005 if batch=="half" else .001
        c["motion"]["level"]=batch;c["motion"]["direction"]=-1 if batch=="reverse" else 1
        for s,t in zip(c["motion"]["segments"],times):
            s["duration_s"]=t
            if batch=="reverse":s["target_deg"]=-s["target_deg"]
        c["duration_s"]=2.5+sum(times)+12
        p["cases"].append(c)
    save(p,f"focused_pitch_{batch}")
