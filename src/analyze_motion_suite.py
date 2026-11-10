"""Audit new-action traces and plot saved Python outputs; no flight reruns."""
import csv
import hashlib
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_passive import differences, read_json, samples, write_json

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"quadcontrol_worktree"))
from core.dynamics import state_derivative
from core.params import ParamLoader
from core.state import QuadState
from experiments.tail_auxiliary.dynamic_allocation import DynamicPlant
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.maneuver_baseline import phase_reference
from simulation.integrator import RungeKutta4Integrator

DATA=ROOT/"runs/motion_suite_v1"
OUT=ROOT/"runs/motion_suite_analysis_v1"


def main():
    assert read_json(DATA/"manifest.json")["status"]=="completed"
    OUT.mkdir(exist_ok=False)
    protocol=read_json(DATA/"protocol.json")
    base=ParamLoader().load(DATA/"quad_params.yaml")
    rows,audits=[],[]
    for s in read_json(DATA/"summary.json"):
        folder=DATA/s["id"];cfg=read_json(folder/"conditions.json");dt=cfg["physics_dt_s"]
        params,cg,positions,_=vehicle_factory(base,protocol,cfg,cfg["physical"])
        aux=DynamicPlant(params,cg,positions,cfg["physical"])
        a,_=samples(folder/"physics.npz");e,_=samples(folder/"actuator_physics.npz");tail,_=samples(folder/"tail_physics.npz")
        calls=[json.loads(l) for l in (folder/"allocation.jsonl").read_text().splitlines()]
        w=e[:,11:16]
        initial=np.r_[np.sqrt(aux.passive.inverse@np.r_[params.body.mass_kg*params.environment.gravity_mps2,0,0,0]),0.]
        old=np.vstack([initial,w[:-1]])
        power=np.maximum(aux.kq*w**3+.5*aux.J*(w*w-old*old)/dt,0)/aux.eta
        H=(aux.J*(old+w)/2)@aux.axes;Hd=(aux.J*(w-old)/dt)@aux.axes
        torque=-Hd-np.cross(a[:,11:14],H)
        aero=(aux.kt*w*w)@aux.matrix.T
        prediction=[]
        for c in calls:
            i=round(c["time_s"]/dt);n=min(round(cfg["control_dt_s"]/dt),len(w)-i)
            prediction.append(float(np.max(np.abs(np.array(c["predicted_speeds_radps"][:n])-w[i:i+n]))))
        replay=[]
        start=cfg["prehover_s"]+cfg["boost_s"]
        length=s["scheduled_motion_s"]
        for fraction in [.2,.5,.8]:
            i=round((start+length*fraction)/dt)
            if i+1>=len(a):continue
            def derivative(y):
                state=QuadState.from_vector(y)
                return state_derivative(state=state,params=params,total_thrust_N=a[i,22],torque_body_Nm=a[i,23:26],
                    force_dist_world_N=state.rotation_wb@tail[i,4:7],
                    torque_dist_body_Nm=tail[i,7:10]-Hd[i]-np.cross(state.angular_velocity_body_radps,H[i])).as_vector()
            result=RungeKutta4Integrator().step(derivative=derivative,state=a[i,1:14],dt_s=dt).state
            replay.append(float(np.max(np.abs(result-a[i+1,1:14]))))
        axis=np.array(cfg["motion"]["axis_world"])
        mask=(a[:,0]>=start)&(a[:,0]<start+length-1e-9)
        ref=np.array([phase_reference(t,cfg)[1] for t in a[mask,0]])
        qref=np.column_stack([np.cos(ref/2),np.sin(ref/2)[:,None]*axis])
        actual=a[mask,7:11]
        cosine=np.abs(np.sum(actual*qref,axis=1))/np.linalg.norm(actual,axis=1)
        dense_error=float(np.rad2deg(2*np.arccos(np.clip(cosine,0,1))).max()) if mask.any() else None
        checks=dict(finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
            clock=bool(np.array_equal(a[:,0],e[:,0]) and np.allclose(np.diff(a[:,0]),dt,atol=1e-10,rtol=0)),
            power_ledger=bool(np.allclose(power,e[:,16:21],atol=1e-7,rtol=0)),
            energy=bool(np.allclose(np.cumsum(power.sum(axis=1))*dt,e[:,-1],atol=1e-7,rtol=0)),
            cap=bool(power.sum(axis=1).max()<=300+1e-6),
            aero_wrench=bool(np.allclose(aero[:,3:],a[:,23:26]+tail[:,7:10],atol=1e-9,rtol=0)),
            rotor_momentum=bool(np.allclose(torque,e[:,27:30],atol=1e-8,rtol=0)),
            actuator_prediction=max(prediction)<1e-6,physical_step_replay=max(replay,default=0.)<1e-10,
            solver_constraints=all(c["selected_constraint_min"]>=-1e-8 for c in calls))
        audits.append(dict(id=s["id"],checks=checks,max_motor_prediction_error_radps=max(prediction),max_sampled_step_error=max(replay,default=0.)))
        z=a[mask,3]
        rows.append(dict(id=s["id"],vehicle=s["vehicle"],kind=cfg["motion"]["kind"],level=cfg["motion"]["level"],direction=cfg["motion"]["direction"],
            passed=s["passed"],failed_checks=[k for k,v in s["checks"].items() if not v],
            tracking_deg=s["motion_max_tracking_error_deg"],dense_tracking_diagnostic_deg=dense_error,
            rate_error_radps=s["motion_max_rate_error_radps"],brake_rate_radps=s["brake_late_max_rate_radps"],
            actual_axis_travel_deg=s["actual_axis_angular_travel_deg"],scheduled_motion_s=length,
            height_loss_m=s["max_altitude_loss_m"],energy_J=s["model_electric_energy_J"],duration_s=s["simulated_duration_s"],
            min_altitude_time_s=float(a[np.argmin(a[:,3]),0]),
            action_peak_to_later_drop_m=float(np.max(np.maximum.accumulate(z)-z)) if len(z) else None,
            action_delta_altitude_m=float(z[-1]-z[0]) if len(z) else None,
            action_energy_J=float(power[mask].sum()*dt),
            action_peak_body_rate_radps=float(np.linalg.norm(a[mask,11:14],axis=1).max()) if mask.any() else None,
            tail_peak_N=float(tail[:,2].max()),tail_impulse_Ns=float(tail[:,2].sum()*dt),
            solver_fallbacks=sum(not c["accepted"] for c in calls),rejected_trials=sum(not t["success"] or not t["feasible"] for c in calls for t in c["trials"])))
    steps=[]
    for name in ["pitch_reversal_fast_plus_C","roll360_fast_plus_C"]:
        d=differences(DATA/name/"physics.npz",DATA/(name+"_dt_half")/"physics.npz")
        d["id"]=name;d["passed"]=all(d[k]<=protocol["validation"][v] for k,v in [("max_position_difference_m","dt_position_m"),("max_attitude_difference_deg","dt_attitude_deg"),("max_body_rate_difference_radps","dt_rate_radps")])
        steps.append(d)
    write_json(OUT/"summary.json",rows)
    with (OUT/"summary.csv").open("w",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    validation=dict(audits=audits,all_audits_passed=all(all(x["checks"].values()) for x in audits),steps=steps)
    write_json(OUT/"validation.json",validation)
    write_json(OUT/"metadata_clarification.json",dict(
        inherited_text="as-run allocation_method.unchanged still mentions reference and acceptance; this is inherited descriptive text",
        actual_conditions="motion, motion_policy and study_scope declare the NEW references/tolerances; physical model and feedback gains reused",
        preservation="as-run configs and archives retained unchanged; prepare script corrected for future use, no physics rerun"))
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig,axs=plt.subplots(2,2,figsize=(12,8),layout="constrained")
        for kind,ax0,ax1 in [("pitch_reversal",axs[0,0],axs[1,0]),("roll360",axs[0,1],axs[1,1])]:
            for v,color,ls in [("A","#555555",":"),("B","#A33D00","--"),("C","#0072B2","-")]:
                folder=DATA/f"{kind}_fast_plus_{v}"
                a,_=samples(folder/"physics.npz");cfg=read_json(folder/"conditions.json");axis=np.array(cfg["motion"]["axis_world"])
                angle=np.rad2deg(np.unwrap(2*np.arctan2(a[:,8:11]@axis,a[:,7])))
                mask=(a[:,0]>=2.4)&(a[:,0]<=4.2)
                ax0.plot(a[mask,0],angle[mask],color=color,ls=ls,label=v)
                ax1.plot(a[:,0],a[:,3],color=color,ls=ls,label=v)
            ts=np.arange(2.4,4.201,.001)
            angles=[np.rad2deg(phase_reference(t,cfg)[1]) for t in ts]
            ax0.plot(ts,angles,color="#6A3D9A",ls="-.",label="Reference")
            ax0.set(title=f"{kind}: fast / positive direction",ylabel="Projected rotation angle (deg)")
            ax1.set(title=f"{kind}: actual altitude",ylabel="Altitude (m)")
        for ax in axs.flat:ax.set_xlabel("Python simulation time (s)");ax.grid(alpha=.2);ax.legend(fontsize=8)
        fig.suptitle("New single-axis actions: 300W / fixed20cm tail / actual Python simulation")
        fig.savefig(ROOT/"figures/motion_suite.png",dpi=170);plt.close(fig)
    files=[f for f in DATA.rglob("*") if f.is_file()]+[Path(__file__)]
    write_json(OUT/"provenance.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    print(json.dumps(dict(cases=len(rows),passed=sum(r["passed"] for r in rows),
        failed=[r["id"] for r in rows if not r["passed"]],steps=steps,
        all_audits_passed=validation["all_audits_passed"],
        peak_C_tail_N=max(r["tail_peak_N"] for r in rows if r["vehicle"]=="C")),indent=2))


if __name__=="__main__":main()
