import copy
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
p=json.loads((ROOT/"configs/geometry_position.json").read_text(encoding="utf-8"))
p["protocol_id"]="motion_suite_v1"
p["baseline_protocol"]["scope"]="new pitch reversal/braking and signed roll references; reused plant and feedback gains"
p["allocation_method"]["unchanged"]="plant, feedback gains, position controller, allocator, fixed180deg geometry; motion reference and action acceptance explicitly replaced"
p["allocation_method"]["not_claimed"]="global optimality, minimum feasible action duration, hardware validation or full trajectory MPC"
p.pop("geometry_scan");p.pop("selection")
p["physical"]["allocator"].update(horizon_s=.01,multistart=True,tail_seed_fractions=[])
p["physical"].update(length_m=.2,height_m=0.,distribution="tip_servo")
p["cases"]=[]
for kind in ["pitch_reversal","roll360"]:
    for level in ["nominal","fast"]:
        for sign in [1,-1]:
            if kind=="pitch_reversal":
                d1,d2=(.35,.50) if level=="nominal" else (.20,.30)
                segments=[dict(phase="pitch_out",duration_s=d1,target_deg=sign*60),
                          dict(phase="brake_hold",duration_s=.12,target_deg=sign*60),
                          dict(phase="pitch_reverse",duration_s=d2,target_deg=-sign*60),
                          dict(phase="brake_hold",duration_s=.12,target_deg=-sign*60),
                          dict(phase="pitch_return",duration_s=d1,target_deg=0)]
                axis=[0,1,0]
            else:
                segments=[dict(phase="roll",duration_s=.9 if level=="nominal" else .65,target_deg=sign*360)]
                axis=[1,0,0]
            motion=dict(kind=kind,level=level,direction=sign,segments=segments,axis_world=axis,
                        require_brake_hold=kind=="pitch_reversal",
                        acceptance=dict(tracking_error_deg=10.,rate_error_radps=1.5,brake_rate_radps=1.))
            duration=p["baseline_protocol"]["prehover_s"]+p["baseline_protocol"]["boost_s"]+sum(s["duration_s"] for s in segments)+12
            for v in "ABC":
                p["cases"].append(dict(id=f"{kind}_{level}_{'plus' if sign>0 else 'minus'}_{v}",vehicle=v,motion=copy.deepcopy(motion),duration_s=duration))
for name in ["pitch_reversal_fast_plus_C","roll360_fast_plus_C"]:
    c=copy.deepcopy(next(c for c in p["cases"] if c["id"]==name))
    c.update(id=name+"_dt_half",physics_dt_s=.0005)
    p["cases"].append(c)
p["study_scope"]="24 matched A/B/C flights over 8 single-axis tasks plus2 predeclared step diagnostics; all maneuver times/tolerances are research assumptions"
p["motion_policy"]="Original positive gravity projection during rotations; no change to inverted lift policy. Pitch has two120ms endpoint holds; brake criterion applies after40ms settling. Rolls are continuous full360, no inverted dwell. 10deg max tracking,1.5rad/s max rate error,20deg total axis-travel discrepancy; inherited recovery/height limits. Completion time is scheduled, not an optimized minimum."
p["comparison_baselines"]=[]
with (ROOT/"configs/motion_suite.json").open("x",encoding="utf-8") as f:json.dump(p,f,indent=2,ensure_ascii=False)
