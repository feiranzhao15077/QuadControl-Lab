"""Freeze two faster levels before results; split independent actions for execution."""
import copy
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
old=json.loads((ROOT/"configs/motion_suite.json").read_text(encoding="utf-8"))
master=dict(protocol_id="motion_boundary_v1",date="2026-11-11",batches=[],
    selection="positive direction only, three matched vehicles; previous two-direction tests retained as context",
    adaptation="If a passing/failing interval is found, report sampled interval without claiming monotonicity or a mathematical optimum. Select at most one close A/C discrepancy for half-step checks; add B only if needed (already present in screen). No threshold changes.")
for kind in ["pitch_reversal","roll360"]:
    p=copy.deepcopy(old)
    p["protocol_id"]=f"motion_boundary_{kind}_v1"
    p["baseline_protocol"]["scope"]="faster action screening with inherited physical model, controller and acceptance"
    p["allocation_method"]["unchanged"]="all physical parameters, controller/allocator, acceptance; only scheduled action duration changes"
    p["cases"]=[]
    for level in ["medium","hard"]:
        for vehicle in "ABC":
            c=copy.deepcopy(next(c for c in old["cases"] if c["id"]==f"{kind}_fast_plus_{vehicle}"))
            c["id"]=f"{kind}_{level}_{vehicle}"
            c["motion"]["level"]=level
            if kind=="pitch_reversal":
                durations=[.15,.12,.22,.12,.15] if level=="medium" else [.10,.12,.14,.12,.10]
            else:
                durations=[.45 if level=="medium" else .30]
            for segment,duration in zip(c["motion"]["segments"],durations):segment["duration_s"]=duration
            c["duration_s"]=2.5+sum(durations)+12
            p["cases"].append(c)
    p["study_scope"]="six positive-direction duration screens, preserving all previous thresholds and12s recovery; simulation only"
    p["comparison_baselines"]=["runs/motion_suite_v1"]
    name=f"motion_boundary_{kind}.json"
    with (ROOT/"configs"/name).open("x",encoding="utf-8") as f:json.dump(p,f,ensure_ascii=False,indent=2)
    master["batches"].append(dict(protocol=f"configs/{name}",out=f"runs/motion_boundary_{kind}_v1"))
with (ROOT/"configs/motion_boundary_plan.json").open("x",encoding="utf-8") as f:json.dump(master,f,ensure_ascii=False,indent=2)
