"""Audit saved position-study physics and counterfactual actuator predictions."""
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
from simulation.integrator import RungeKutta4Integrator

DATA=ROOT/"runs/geometry_closed_loop_v1"
OUT=ROOT/"runs/geometry_analysis_v1"


def main():
    assert read_json(DATA/"manifest.json")["status"]=="completed"
    OUT.mkdir(exist_ok=False)
    protocol=read_json(DATA/"protocol.json")
    base=ParamLoader().load(DATA/"quad_params.yaml")
    rows,audits=[],[]
    for summary in read_json(DATA/"summary.json"):
        folder=DATA/summary["id"]
        cfg=read_json(folder/"conditions.json")
        p=cfg["physical"]
        dt,dtc=cfg["physics_dt_s"],cfg["control_dt_s"]
        params,cg,positions,meta=vehicle_factory(base,protocol,cfg,p)
        aux=DynamicPlant(params,cg,positions,p)
        a,_=samples(folder/"physics.npz")
        e,_=samples(folder/"actuator_physics.npz")
        tail,_=samples(folder/"tail_physics.npz")
        calls=[json.loads(line) for line in (folder/"allocation.jsonl").read_text().splitlines()]
        initial=np.r_[np.sqrt(aux.passive.inverse@np.r_[params.body.mass_kg*params.environment.gravity_mps2,0,0,0]),0.]
        w=e[:,11:16]
        old=np.vstack([initial,w[:-1]])
        power=np.maximum(aux.kq*w**3+.5*aux.J*(w*w-old*old)/dt,0)/aux.eta
        H=(aux.J*(old+w)/2)@aux.axes
        Hd=(aux.J*(w-old)/dt)@aux.axes
        angular=-Hd-np.cross(a[:,11:14],H)
        aero=(aux.kt*w*w)@aux.matrix.T
        speed_errors,power_errors,prediction_errors=[],[],[]
        for call in calls:
            i=round(call["time_s"]/dt)
            # Replanned commands invalidate the later hypothetical trajectory:
            # compare actual data only up to the NEXT control tick.
            n=min(round(dtc/dt),len(w)-i)
            predicted=np.array(call["predicted_speeds_radps"])
            speed_errors.append(float(np.max(np.abs(predicted[:n]-w[i:i+n]))))
            power_errors.append(float(np.max(np.abs(np.array(call["predicted_power_W"][:n])-power[i:i+n].sum(axis=1)))))
            prior=np.vstack([call["old_radps"],predicted[:-1]])
            ph=(aux.J*(prior+predicted)/2)@aux.axes
            phd=(aux.J*(predicted-prior)/dt)@aux.axes
            pw=(aux.kt*predicted**2)@aux.matrix.T
            pw[:,3:]-=phd+np.cross(np.array(call["body_rate_radps"]),ph)
            prediction_errors.append(float(np.max(np.abs(pw.mean(axis=0)-call["predicted_wrench"]))))
        replay_errors=[]
        for time in [2.7,3.17,3.6]:
            i=round(time/dt)
            if i+1>=len(a):continue
            def derivative(y):
                state=QuadState.from_vector(y)
                return state_derivative(state=state,params=params,total_thrust_N=a[i,22],torque_body_Nm=a[i,23:26],
                    force_dist_world_N=state.rotation_wb@tail[i,4:7],
                    torque_dist_body_Nm=tail[i,7:10]-Hd[i]-np.cross(state.angular_velocity_body_radps,H[i])).as_vector()
            replay=RungeKutta4Integrator().step(derivative=derivative,state=a[i,1:14],dt_s=dt).state
            replay_errors.append(float(np.max(np.abs(replay-a[i+1,1:14]))))
        checks=dict(finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
            clock=bool(np.array_equal(a[:,0],e[:,0]) and np.allclose(np.diff(a[:,0]),dt,atol=1e-10,rtol=0)),
            aero_torque=bool(np.allclose(aero[:,3:],a[:,23:26]+tail[:,7:10],atol=1e-9,rtol=0)),
            electric_ledger=bool(np.allclose(power,e[:,16:21],atol=1e-7,rtol=0)),
            energy=bool(np.allclose(np.cumsum(power.sum(axis=1))*dt,e[:,-1],atol=1e-7,rtol=0)),
            power_limit=bool(power.sum(axis=1).max()<=p["power_cap_W"]+1e-6),
            momentum=bool(np.allclose(angular,e[:,27:30],atol=1e-8,rtol=0)),
            first_control_interval_motor_prediction=max(speed_errors)<1e-6,
            first_control_interval_power_prediction=max(power_errors)<1e-5,
            full_counterfactual_wrench_prediction=max(prediction_errors)<1e-8,
            prediction_feasible=all(c["selected_constraint_min"]>=-1e-8 for c in calls),
            actual_step_replay=max(replay_errors)<1e-10)
        audits.append(dict(id=summary["id"],checks=checks,max_motor_prediction_error_radps=max(speed_errors),
                           max_power_prediction_error_W=max(power_errors),max_rk4_step_error=max(replay_errors)))
        rows.append(dict(id=summary["id"],vehicle=summary["vehicle"],L_m=p["length_m"],height_m=p["height_m"],
            horizon_ms=1000*p["allocator"]["horizon_s"],passed=summary["passed"],failed_checks=[k for k,v in summary["checks"].items() if not v],
            height_loss_m=summary["max_altitude_loss_m"],inverted_error_deg=summary["inversion_max_error_deg"],
            inverted_rate_radps=summary["inversion_max_rate_radps"],energy_J=summary["model_electric_energy_J"],
            final_speed_mps=summary["final_window_max"]["speed_mps"],
            tail_peak_N=float(tail[:,2].max()),tail_impulse_Ns=float(tail[:,2].sum()*dt),
            solver_fallbacks=sum(not c["accepted"] for c in calls),
            rejected_trials=sum(not c["success"] or not c["feasible"] for call in calls for c in call["trials"]),
            power_governor_steps=summary["power_limited_steps"]))
    regression=differences(ROOT/"runs/dynamic_allocation_v1/C_dynamic_P300/physics.npz",DATA/"C020_replay/physics.npz")
    step=differences(DATA/"C006_H010/physics.npz",DATA/"C006_H010_dt_half/physics.npz")
    step["passed"]=all(step[k]<=protocol["validation"][v] for k,v in [("max_position_difference_m","dt_position_m"),("max_attitude_difference_deg","dt_attitude_deg"),("max_body_rate_difference_radps","dt_rate_radps")])
    validation=dict(audits=audits,all_trace_checks_passed=all(all(a["checks"].values()) for a in audits),regression=regression,dt_half=step)
    write_json(OUT/"summary.json",rows)
    write_json(OUT/"validation.json",validation)
    with (OUT/"summary.csv").open("w",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    static=read_json(ROOT/"runs/geometry_static_v1/summary.json")
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig,axs=plt.subplots(1,3,figsize=(14,4.5),layout="constrained")
        for k,color,ls in [(.008,"#555555",":"),(.012,"#0072B2","-"),(.02,"#A33D00","--")]:
            select=[r for r in static if r["height_m"]==0 and r["distribution"]=="tip_servo" and r["kappa_m"]==k]
            axs[0].plot([100*r["length_m"] for r in select],[r["main_compensation_N_per_N_tail"] for r in select],marker="o",ls=ls,color=color,label=f"Tail kappa={k:.3f} m")
            axs[1].plot([100*r["length_m"] for r in select],[r["max_inverted_balanced_upward_N"] for r in select],marker="o",ls=ls,color=color,label=f"Tail kappa={k:.3f} m")
        axs[0].axhline(1,color="#777777",ls="-.")
        for dist,h,label,color,ls in [("tip_servo",0.,"Standard / z=0","#0072B2","-"),("tip_servo",.06,"Standard / z=+6 cm","#A33D00","--"),("inboard_servo_ideal",0.,"Servo inboard / ideal","#555555",":"),("inboard_servo_link5g",0.,"Servo inboard / +5g link","#6A3D9A","-.")]:
            select=[r for r in static if r["height_m"]==h and r["distribution"]==dist and r["kappa_m"]==.012]
            axs[2].plot([100*r["length_m"] for r in select],[r["Iyy_kgm2"]/.0073367 for r in select],marker="o",ls=ls,color=color,label=label)
        axs[0].set(title="Steady three-axis torque compensation",ylabel="Main thrust / tail thrust (N/N)")
        axs[1].set(title="Balanced inverted propulsion, tail <=4N",ylabel="Maximum net upward propulsion (N)")
        axs[2].set(title="Explicit assembly mass assumptions",ylabel="Pitch inertia / original pitch inertia")
        for ax in axs:ax.set_xlabel("Aft distance from original center (cm)");ax.grid(alpha=.2);ax.legend(fontsize=8)
        fig.suptitle("Static calculations only: geometry, reaction torque and mass layout")
        fig.savefig(ROOT/"figures/geometry_static.png",dpi=170);plt.close(fig)
        fig,axs=plt.subplots(2,2,figsize=(12,8),layout="constrained")
        for name,label,color,ls in [("A_H010","A original","#555555",":"),("C020_H010","C aft20cm","#A33D00","--"),("C006_H010","C aft6cm","#0072B2","-"),("C030_H010","C aft30cm","#6A3D9A","-.")]:
            a,_=samples(DATA/name/"physics.npz");t,_=samples(DATA/name/"tail_physics.npz")
            axs[0,0].plot(a[:,0],a[:,3],label=label,color=color,ls=ls)
            axs[0,1].plot(t[:,0],t[:,2],label=label,color=color,ls=ls)
        for name,label,color,ls in [("C006_H010","z=0","#0072B2","-"),("C006_Zplus006_H010","z=+6cm","#A33D00","--"),("C006_Zminus006_H010","z=-6cm","#555555",":")]:
            a,_=samples(DATA/name/"physics.npz");axs[1,0].plot(a[:,0],a[:,3],label=label,color=color,ls=ls)
        for name,label,color,ls in [("A_H090","A / H90ms","#555555",":"),("C020_H090","C20 / H90ms","#A33D00","--"),("C006_H090","C6 / H90ms","#6A3D9A","-."),("C006_H010","C6 / H10ms","#0072B2","-")]:
            a,_=samples(DATA/name/"physics.npz");mask=(a[:,0]>=3.15)&(a[:,0]<3.3)
            axs[1,1].plot(a[mask,0],np.linalg.norm(a[mask,11:14],axis=1),label=label,color=color,ls=ls)
        axs[0,0].set(title="Aft distance: same 10ms allocator",ylabel="Actual simulated altitude (m)")
        axs[0,1].set(title="Actual fifth-rotor use: H=10ms",ylabel="Tail thrust magnitude (N)",xlim=(2.4,4.1))
        axs[1,0].set(title="Height offset at aft6cm, H=10ms",ylabel="Actual simulated altitude (m)")
        axs[1,1].set(title="Held-demand horizon sensitivity",ylabel="Inverted body angular speed (rad/s)")
        axs[1,1].axhline(1,color="#777777",ls="-.")
        for ax in axs.flat:ax.set_xlabel("Python simulation time (s)");ax.grid(alpha=.2);ax.legend(fontsize=8)
        fig.suptitle("Fixed geometry / 300W / actual simulation: no in-flight morphing")
        fig.savefig(ROOT/"figures/geometry_closed_loop.png",dpi=170);plt.close(fig)
    files=[f for f in DATA.rglob("*") if f.is_file()]+[Path(__file__)]
    write_json(OUT/"provenance.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    write_json(OUT/"semantics.json",dict(long_horizon="Frozen body rate and current wrench; commands hypothesized constant for90ms, replanned every10ms. Only first10ms can be compared to actual trajectory. This is not task-level MPC.",geometry="Full CG/inertia reassembled for each fixed geometry; original physics kernels retained",clearance="Conditional rotor clearance estimates only; no fuselage or wake model"))
    print(json.dumps(dict(rows=rows,regression=regression,dt_half=step,all_trace_checks_passed=validation["all_trace_checks_passed"]),indent=2))


if __name__=="__main__":main()
