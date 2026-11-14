"""Independent midpoint ledger audits and bounded numerical/benefit gates."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"quadcontrol_worktree"))
from core.params import ParamLoader
from core.state import QuadState
from core.dynamics import state_derivative
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.midpoint_response import MidpointPlant
from experiments.tail_auxiliary.maneuver_baseline import ResearchEnvironment
from simulation.integrator import RungeKutta4Integrator
from analyze_robust_closed_loop import compare


def read(p):return json.loads(p.read_text(encoding="utf-8"))


def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf-8")


def array(p):
    with np.load(p) as z:return z["samples"]


def audit(folder,protocol,base):
    cfg=read(folder/"conditions.json");s=read(folder/"summary.json");dt=cfg["physics_dt_s"]
    params,cg,positions,_=vehicle_factory(base,protocol,cfg,cfg["physical"])
    p=MidpointPlant(params,cg,positions,cfg["physical"])
    env=ResearchEnvironment(cfg)
    a=array(folder/"physics.npz");e=array(folder/"actuator_physics.npz");m=array(folder/"midpoint_physics.npz");tail=array(folder/"tail_physics.npz")
    old,mid,end,driver=[m[:,i:i+5] for i in [1,6,11,16]]
    expected_mid=driver+(old-driver)*np.exp(-dt/(2*p.taus))
    expected_end=driver+(old-driver)*np.exp(-dt/p.taus)
    power=np.maximum(p.kq*mid**3+.5*p.J*(end**2-old**2)/dt,0)/p.eta
    H=(p.J*mid)@p.axes;Hd=(p.J*(end-old)/dt)@p.axes
    gyro=-Hd-np.cross(a[:,11:14],H)
    thrust=p.kt*mid**2
    main=np.cross(positions[None,:,:],thrust[:,:4,None]*np.array([0.,0.,1.])).sum(axis=1)
    main[:,2]-=(p.kq[:4]*mid[:,:4]**2)@p.axes[:4,2]
    force=thrust[:,4,None]*p.column[:3]
    tail_position=np.array([-cfg["physical"]["length_m"],0,cfg["physical"].get("height_m",0)])-cg
    tail_torque=np.cross(tail_position,force)-cfg["physical"]["spin"]*cfg["physical"]["kappa_m"]*force
    logs=[json.loads(line) for line in (folder/"allocation.jsonl").read_text().splitlines()]
    errors=[]
    for r in logs:
        i=round(r["time_s"]/dt);n=min(len(r["predicted_speeds_radps"]),len(end)-i)
        errors.append(float(np.max(np.abs(end[i:i+n]-r["predicted_speeds_radps"][:n]))))
    replay=[]
    for f in [.2,.5,.8]:
        i=round((2.5+s["scheduled_motion_s"]*f)/dt)
        if i+1>=len(a):continue
        def derivative(y):
            state=QuadState.from_vector(y);external=env.forces(state=state,time_s=float(a[i,0]))
            return state_derivative(state=state,params=params,total_thrust_N=float(thrust[i,:4].sum()),torque_body_Nm=main[i],
                force_dist_world_N=external.force_world_N+state.rotation_wb@force[i],
                torque_dist_body_Nm=external.torque_body_Nm+tail_torque[i]-Hd[i]-np.cross(state.angular_velocity_body_radps,H[i])).as_vector()
        y=RungeKutta4Integrator().step(derivative=derivative,state=a[i,1:14],dt_s=dt).state
        replay.append(float(np.max(np.abs(y-a[i+1,1:14]))))
    checks=dict(finite=all(np.isfinite(x).all() for x in [a,e,m,tail]),
        clock=all(np.array_equal(a[:,0],x[:,0]) for x in [e,m,tail]) and np.allclose(np.diff(a[:,0]),dt,atol=1e-10,rtol=0),
        motor_continuity=np.allclose(old[1:],end[:-1],atol=1e-12,rtol=0),
        motor_exact=np.allclose(mid,expected_mid,atol=1e-11,rtol=0) and np.allclose(end,expected_end,atol=1e-11,rtol=0),
        actual_state_logging=np.allclose(end,e[:,11:16],atol=1e-11,rtol=0),
        power=np.allclose(power,e[:,16:21],atol=1e-7,rtol=0) and power.sum(axis=1).max()<=300+1e-6,
        energy=np.allclose(power.sum(axis=1).cumsum()*dt,e[:,-1],atol=1e-7,rtol=0),
        main_wrench=np.allclose(main,a[:,23:26],atol=1e-9,rtol=0) and np.allclose(thrust[:,:4].sum(axis=1),a[:,22],atol=1e-9,rtol=0),
        tail_wrench=np.allclose(force,tail[:,4:7],atol=1e-9,rtol=0) and np.allclose(tail_torque,tail[:,7:10],atol=1e-9,rtol=0),
        momentum=np.allclose(gyro,e[:,27:30],atol=1e-8,rtol=0),
        prediction=max(errors)<1e-6,rigid_replay=max(replay,default=1.)<1e-10,
        strict_feasibility=all(r["selected_constraint_min"]>=0 for r in logs),
        seed_dominance=all(r["objective"]<=r["best_seed_objective"]+1e-10 for r in logs))
    checks={k:bool(v) for k,v in checks.items()}
    if cfg["motion"]["kind"]=="pitch_reversal":
        shaft=(p.kq[:4]*mid[:,:4]**3).sum(axis=1)
        checks["main_shaft_proxy"]=bool(np.allclose(shaft,a[:,26],atol=1e-8,rtol=0) and np.allclose(np.r_[0.,np.cumsum(shaft[:-1])*dt],a[:,27],atol=1e-7,rtol=0))
    row=dict(id=s["id"],vehicle=s["vehicle"],kind=cfg["motion"]["kind"],level=cfg["motion"]["level"],
        direction=cfg["motion"]["direction"],physics_dt_s=dt,scheduled_motion_s=s["scheduled_motion_s"],
        passed=s["passed"],checks=s["checks"],failed_checks=[k for k,v in s["checks"].items() if not v],
        tracking_deg=s["motion_max_tracking_error_deg"],rate_error_radps=s["motion_max_rate_error_radps"],
        brake_rate_radps=s["brake_late_max_rate_radps"],height_loss_m=s["max_altitude_loss_m"],
        energy_J=s["model_electric_energy_J"],ground=s["abort_reason"]=="ground_plane_reached",
        final_speed_mps=s["final_window_max"]["speed_mps"],tail_peak_N=float(tail[:,2].max()),tail_impulse_Ns=float(tail[:,2].sum()*dt),
        failed_solver_trials=sum(not t["success"] for r in logs for t in r["trials"]),
        nonconverged_selected=sum(r["selection_status"]=="nonconverged_feasible_candidate" for r in logs),
        power_governor_steps=int(np.sum(e[:,-3]<1-1e-8)))
    return row,dict(id=s["id"],checks=checks,max_motor_prediction_radps=max(errors),max_rigid_replay=max(replay,default=0.))


def main():
    parser=argparse.ArgumentParser();parser.add_argument("--stage",choices=["roll","pitch","roll_quarter","pitch_quarter"],required=True);args=parser.parse_args()
    stage=args.stage
    out=ROOT/f"runs/focused_{stage}_analysis_v1";out.mkdir(exist_ok=False)
    prefix="midpoint_roll" if stage.startswith("roll") else "focused_pitch"
    batches=(["base","half"] if stage=="roll" else ["slow","middle","fast","reverse","half"]) if not stage.endswith("quarter") else ["quarter"]
    rows,checks,files=[],[],[Path(__file__)]
    for batch in batches:
        dataset=ROOT/f"runs/{prefix}_{batch}_v1"
        assert read(dataset/"manifest.json")["status"]=="completed"
        protocol=read(dataset/"protocol.json");base=ParamLoader().load(dataset/"quad_params.yaml")
        for s in read(dataset/"summary.json"):
            row,check=audit(dataset/s["id"],protocol,base);row["batch"]=batch
            rows.append(row);checks.append(check)
        files.extend(f for f in dataset.rglob("*") if f.is_file())
    pairs=[]
    for r in rows:
        if r["batch"] not in ["half","quarter"]:continue
        leftbatch="half" if r["batch"]=="quarter" else ("base" if prefix=="midpoint_roll" else "middle")
        leftid=f"midpoint_roll_{r['vehicle']}_{leftbatch}" if prefix=="midpoint_roll" else f"focused_pitch_{leftbatch}_{r['vehicle']}"
        left=ROOT/f"runs/{prefix}_{leftbatch}_v1"/leftid
        right=ROOT/f"runs/{prefix}_{r['batch']}_v1"/r["id"]
        d=compare(left,right);d.update(vehicle=r["vehicle"],left=str(left.relative_to(ROOT)),right=str(right.relative_to(ROOT)),
            same_pass_classification=read(left/"summary.json")["passed"]==r["passed"])
        pairs.append(d)
    success=all(all(c["checks"].values()) for c in checks)
    write(out/"summary.json",rows);write(out/"validation.json",dict(all_passed=success,audits=checks));write(out/"step_pairs.json",pairs)
    with (out/"summary.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    if not stage.endswith("quarter"):
        affected=[p["vehicle"] for p in pairs if not p["within_old_diagnostic_limits"]]
        if affected:
            p=read(ROOT/f"configs/{prefix}_half.json");p["protocol_id"]=f"{prefix}_quarter_v1"
            p["cases"]=[c for c in p["cases"] if c["vehicle"] in affected]
            for c in p["cases"]:c["id"]=c["id"].replace("half","quarter");c["physics_dt_s"]=.00025
            p["selection_reason"]="Predeclared quarter-step follow-up for failed numerical diagnostic; no policy/criteria change"
            with (ROOT/f"configs/{prefix}_quarter.json").open("x",encoding="utf-8") as f:json.dump(p,f,ensure_ascii=False,indent=2)
        write(out/"gate.json",dict(audits_passed=success,convergence_passed=not affected,quarter_vehicles=affected))
    else:write(out/"gate.json",dict(audits_passed=success,convergence_passed=all(p["within_old_diagnostic_limits"] for p in pairs)))
    write(out/"input_hashes.json",{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    print(json.dumps(dict(rows=rows,pairs=pairs,audits_passed=success),ensure_ascii=False,indent=2))


if __name__=="__main__":main()
