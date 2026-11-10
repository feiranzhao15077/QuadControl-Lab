"""Analyze finite sampled failure boundaries; no flight reruns or threshold edits."""
import csv
import hashlib
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_passive import read_json,samples,write_json,differences

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"quadcontrol_worktree"))
from core.params import ParamLoader
from core.dynamics import state_derivative
from core.state import QuadState
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.dynamic_allocation import DynamicPlant
from simulation.integrator import RungeKutta4Integrator

OUT=ROOT/"runs/motion_boundary_analysis_v1"
DATA=[ROOT/f"runs/motion_boundary_{kind}_v1" for kind in ["pitch_reversal","roll360"]]


def audit(folder,s,protocol,base):
    cfg=read_json(folder/"conditions.json");dt=cfg["physics_dt_s"]
    params,cg,positions,_=vehicle_factory(base,protocol,cfg,cfg["physical"])
    aux=DynamicPlant(params,cg,positions,cfg["physical"])
    a,_=samples(folder/"physics.npz");e,_=samples(folder/"actuator_physics.npz");t,_=samples(folder/"tail_physics.npz")
    calls=[json.loads(l) for l in (folder/"allocation.jsonl").read_text().splitlines()]
    with (folder/"control.csv").open(encoding="utf-8") as f:controls=list(csv.DictReader(f))
    initial=np.r_[np.sqrt(aux.passive.inverse@np.r_[params.body.mass_kg*params.environment.gravity_mps2,0,0,0]),0.]
    w=e[:,11:16];old=np.vstack([initial,w[:-1]])
    p=np.maximum(aux.kq*w**3+.5*aux.J*(w*w-old*old)/dt,0)/aux.eta
    H=(aux.J*(old+w)/2)@aux.axes;Hd=(aux.J*(w-old)/dt)@aux.axes
    aero=(aux.kt*w*w)@aux.matrix.T
    gyro=-Hd-np.cross(a[:,11:14],H)
    errors=[]
    for c in calls:
        i=round(c["time_s"]/dt);n=min(len(c["predicted_speeds_radps"]),len(w)-i)
        errors.append(float(np.max(np.abs(w[i:i+n]-c["predicted_speeds_radps"][:n]))))
    replay=[]
    for f in [.2,.5,.8]:
        i=round((2.5+s["scheduled_motion_s"]*f)/dt)
        if i+1>=len(a):continue
        def derivative(y):
            state=QuadState.from_vector(y)
            return state_derivative(state=state,params=params,total_thrust_N=a[i,22],torque_body_Nm=a[i,23:26],
                force_dist_world_N=state.rotation_wb@t[i,4:7],torque_dist_body_Nm=t[i,7:10]-Hd[i]-np.cross(state.angular_velocity_body_radps,H[i])).as_vector()
        result=RungeKutta4Integrator().step(derivative=derivative,state=a[i,1:14],dt_s=dt).state
        replay.append(float(np.max(np.abs(result-a[i+1,1:14]))))
    active=[r for r in controls if r["phase"] not in ["hover","boost","recovery"]]
    ac=[c for c in calls if 2.5<=c["time_s"]<2.5+s["scheduled_motion_s"]-1e-9]
    residual=max((float(np.linalg.norm(np.array(c["predicted_wrench"])[3:]-np.array(c["requested_wrench"])[3:])) for c in ac),default=0)
    checks=dict(finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
        clocks=bool(np.array_equal(a[:,0],e[:,0]) and np.allclose(np.diff(a[:,0]),dt,rtol=0,atol=1e-10)),
        energy=bool(np.allclose(np.cumsum(p.sum(axis=1))*dt,e[:,-1],atol=1e-7,rtol=0)),
        power=bool(np.allclose(p,e[:,16:21],atol=1e-7,rtol=0) and p.sum(axis=1).max()<=300+1e-6),
        aero=bool(np.allclose(aero[:,3:],a[:,23:26]+t[:,7:10],atol=1e-9,rtol=0)),
        momentum=bool(np.allclose(gyro,e[:,27:30],atol=1e-8,rtol=0)),
        prediction=max(errors)<1e-6,step_replay=bool(replay and max(replay)<1e-10),
        selected_constraints=all(c["selected_constraint_min"]>=-1e-8 for c in calls))
    row=dict(id=s["id"],kind=cfg["motion"]["kind"],level=cfg["motion"]["level"],vehicle=s["vehicle"],
        seconds=s["scheduled_motion_s"],passed=s["passed"],failed_checks=[k for k,v in s["checks"].items() if not v],
        tracking_deg=s["motion_max_tracking_error_deg"],rate_error_radps=s["motion_max_rate_error_radps"],
        brake_rate_radps=s["brake_late_max_rate_radps"],travel_deg=s["actual_axis_angular_travel_deg"],
        height_loss_m=s["max_altitude_loss_m"],energy_J=s["model_electric_energy_J"],duration_s=s["simulated_duration_s"],
        abort_reason=s["abort_reason"],final_speed_mps=s["final_window_max"]["speed_mps"],
        tail_peak_N=float(t[:,2].max()),tail_impulse_Ns=float(t[:,2].sum()*dt),
        torque_limit_cycles=sum("TORQUE_LIMIT" in r["rate_flags"] for r in active),
        output_limit_cycles=sum("OUTPUT_LIMIT" in r["rate_flags"] for r in active),
        predicted_torque_residual_Nm=residual,solver_fallbacks=sum(not c["accepted"] for c in calls),
        rejected_trials=sum(not trial["success"] or not trial["feasible"] for c in calls for trial in c["trials"]))
    return row,dict(id=s["id"],checks=checks,max_motor_error_radps=max(errors),max_step_error=max(replay,default=0.))


def main():
    OUT.mkdir(exist_ok=False)
    rows,audits=[],[]
    for dataset in DATA:
        assert read_json(dataset/"manifest.json")["status"]=="completed"
        protocol=read_json(dataset/"protocol.json");base=ParamLoader().load(dataset/"quad_params.yaml")
        for s in read_json(dataset/"summary.json"):
            row,check=audit(dataset/s["id"],s,protocol,base);rows.append(row);audits.append(check)
    old=read_json(ROOT/"runs/motion_suite_analysis_v1/summary.json")
    intervals=[]
    for kind in ["pitch_reversal","roll360"]:
        for v in "ABC":
            prior=[r for r in old if r["kind"]==kind and r["vehicle"]==v and r["direction"]==1 and not r["id"].endswith("dt_half")]
            passing=[r["scheduled_motion_s"] for r in prior if r["passed"]]+[r["seconds"] for r in rows if r["kind"]==kind and r["vehicle"]==v and r["passed"]]
            failing=[r["seconds"] for r in rows if r["kind"]==kind and r["vehicle"]==v and not r["passed"]]
            intervals.append(dict(kind=kind,vehicle=v,shortest_tested_pass_s=min(passing),longest_tested_fail_s=max(failing,default=None),interpretation="sampled split only; not a proven monotonic or physical optimum"))
    write_json(OUT/"summary.json",rows);write_json(OUT/"sampled_intervals.json",intervals)
    stepdatasets=[ROOT/"runs/motion_boundary_roll_step_v1",ROOT/"runs/motion_boundary_roll_B_step_v1"]
    for d in stepdatasets:assert read_json(d/"manifest.json")["status"]=="completed"
    step_rows=[]
    for stepdata,s in [(d,s) for d in stepdatasets for s in read_json(d/"summary.json")]:
        step_protocol=read_json(stepdata/"protocol.json");base=ParamLoader().load(stepdata/"quad_params.yaml")
        row,check=audit(stepdata/s["id"],s,step_protocol,base);audits.append(check)
        original=s["id"].removesuffix("_dt_half")
        diff=differences(DATA[1]/original/"physics.npz",stepdata/s["id"]/"physics.npz")
        diff["within_previous_diagnostic_limits"]=all(diff[k]<=step_protocol["validation"][v] for k,v in [("max_position_difference_m","dt_position_m"),("max_attitude_difference_deg","dt_attitude_deg"),("max_body_rate_difference_radps","dt_rate_radps")])
        diff["same_pass_classification"]=row["passed"]==next(r["passed"] for r in rows if r["id"]==original)
        diff["same_ground_event"]=(row["abort_reason"]=="ground_plane_reached")== (next(r["abort_reason"] for r in rows if r["id"]==original)=="ground_plane_reached")
        row["trajectory_comparison"]=diff;step_rows.append(row)
    write_json(OUT/"step_diagnostics.json",step_rows)
    write_json(OUT/"validation.json",dict(audits=audits,all_passed=all(all(a["checks"].values()) for a in audits)))
    with (OUT/"summary.csv").open("w",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig,axs=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
        for kind,ax in zip(["pitch_reversal","roll360"],axs):
            for v,color,marker,ls in [("A","#555555","o",":"),("B","#A33D00","s","--"),("C","#0072B2","^","-")]:
                rr=[r for r in rows if r["kind"]==kind and r["vehicle"]==v]
                points=sorted([(r["seconds"],r["rate_error_radps"]) for r in rr]+[(r["scheduled_motion_s"],r["rate_error_radps"]) for r in old if r["kind"]==kind and r["vehicle"]==v and r["direction"]==1 and not r["id"].endswith("dt_half")])
                ax.plot([p[0] for p in points],[p[1] for p in points],color=color,marker=marker,ls=ls,label=v)
            ax.axhline(1.5,color="#777777",ls="-.",label="Rate-error threshold")
            ax.set(title=kind,xlabel="Scheduled motion duration (s)",ylabel="Max body-rate tracking error (rad/s)")
            ax.grid(alpha=.2);ax.legend()
        fig.suptitle("Positive-direction duration samples / 300W / actual Python results")
        fig.savefig(ROOT/"figures/motion_boundary.png",dpi=170);plt.close(fig)
        fig,ax=plt.subplots(figsize=(8,4.5),layout="constrained")
        for dataset,name,label,color,ls in [
            (DATA[1],"roll360_hard_A","A / 1 ms","#555555",":"),
            (DATA[1],"roll360_hard_C","C / 1 ms","#0072B2","-"),
            (stepdatasets[0],"roll360_hard_C_dt_half","C / 0.5 ms","#A33D00","--"),
            (stepdatasets[1],"roll360_hard_B_dt_half","B / 0.5 ms","#6A3D9A","-.")]:
            a,_=samples(dataset/name/"physics.npz")
            ax.plot(a[:,0],a[:,3],label=label,color=color,ls=ls)
        ax.axhline(0,color="#777777",ls="--")
        ax.set(xlabel="Python simulation time (s)",ylabel="Altitude (m)",title="Hard roll: recovery/ground outcome is step sensitive")
        ax.grid(alpha=.2);ax.legend()
        fig.savefig(ROOT/"figures/motion_boundary_step.png",dpi=170);plt.close(fig)
    files=[f for d in DATA+stepdatasets for f in d.rglob("*") if f.is_file()]+[Path(__file__)]
    write_json(OUT/"provenance.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    print(json.dumps(dict(rows=rows,intervals=intervals,audit_passed=all(all(a["checks"].values()) for a in audits)),indent=2))


if __name__=="__main__":main()
