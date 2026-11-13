"""Bounded offline solves and independent original-plant open-loop replays."""
import argparse
import os
for _name in ["OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"]:
    os.environ[_name] = "1"
import copy
import csv
import hashlib
import importlib.metadata
import json
import subprocess
import sys
import time
import traceback
import zipfile
from pathlib import Path

import casadi as ca
import numpy as np
from offline_pitch_model import ROOT, REPO, Case, archived, read, write
from core.state import QuadState
from core.motor import rotor_forces
from simulation.clock import SimulationClock
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import RotorCommand, RotorState
from experiments.tail_auxiliary.midpoint_response import MidpointPlant, MidpointSimulationPlant
from experiments.tail_auxiliary.maneuver_baseline import ResearchEnvironment, attitude_distance_deg, phase_reference
from experiments.tail_auxiliary.motions import axis_reference, motion_metrics


def snapshot(out):
    paths = {Path(__file__).resolve(), ROOT/"src/offline_pitch_model.py"}
    for module in list(sys.modules.values()):
        file = getattr(module, "__file__", None)
        if file:
            p = Path(file).resolve()
            if p.suffix == ".py" and p.is_relative_to(REPO):
                paths.add(p)
    hashes = {}
    with zipfile.ZipFile(out/"source_snapshot.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for p in sorted(paths):
            data = p.read_bytes(); name = str(p.relative_to(ROOT))
            archive.writestr(name, data)
            hashes[name] = hashlib.sha256(data).hexdigest()
    write(out/"source_hashes.json", hashes)
    (out/"plan.json").write_bytes((ROOT/"configs/offline_pitch_plan.json").read_bytes())


def summarize(records, dense, final, cfg, aux, abort):
    a = cfg["acceptance"]
    last = [r for r in records if r["time_s"] >= cfg["duration_s"]-a["final_window_s"]]
    keys = ["position_error_m", "speed_mps", "attitude_upright_error_deg", "body_rate_radps"]
    finals = {k:max((r[k] for r in last), default=None) for k in keys}
    minimum = min(float(dense[:, 3].min()), float(final[2]))
    checks = dict(completed=abort is None,
        recovered_position=bool(last and finals[keys[0]]<=a["final_position_error_m"]),
        recovered_speed=bool(last and finals[keys[1]]<=a["final_speed_mps"]),
        recovered_attitude=bool(last and finals[keys[2]]<=a["final_attitude_error_deg"]),
        recovered_rate=bool(last and finals[keys[3]]<=a["final_body_rate_radps"]),
        altitude_budget=cfg["initial_altitude_m"]-minimum<=a["max_altitude_loss_m"])
    more, metrics = motion_metrics(records, cfg); checks.update(more)
    return dict(passed=all(checks.values()), checks=checks, **metrics, final_window_max=finals,
        min_altitude_m=minimum, max_altitude_loss_m=max(0., cfg["initial_altitude_m"]-minimum),
        final_state=final.tolist(), abort_reason=abort, physics_steps=len(dense), control_samples=len(records),
        model_electric_energy_J=aux.electric_energy,
        peak_model_electric_W=max(float(np.sum(r[16:21])) for r in aux.extra_rows),
        power_governor_steps=sum(int(r[-3]<1-1e-8) for r in aux.extra_rows),
        driver_clipped_steps=sum(int(r[-2]) for r in aux.extra_rows),
        tail_peak_N=max(r[2] for r in aux.rows),
        tail_impulse_Ns=sum(r[2] for r in aux.rows)*cfg["physics_dt_s"],
        semantics="Original Python plant, archived fixed10ms driver sequence, open-loop feasibility replay; not feedback or hardware")


def replay(case, commands, out, dt=.001, controller=None):
    out.mkdir(exist_ok=False)
    cfg = copy.deepcopy(case.cfg); cfg["physics_dt_s"] = dt
    cfg["actual_execution"] = dict(control="Saved 10ms driver sequence, no feedback during replay",
        physics_source_commit=case.plan["physics_source_commit"],
        inherited_inactive_fields=["collective_policy", "nominal_feedback", "controller gains"],
        note="Inherited task metadata is retained; commands.npz defines the executed inputs.")
    if controller is not None:
        cfg["actual_execution"]["control"] = "Archived feedforward plus local TVLQR feedback at 10ms; ideal full-state observation"
    write(out/"conditions.json", cfg)
    np.savez_compressed(out/("reference_commands.npz" if controller is not None else "commands.npz"), time_s=np.arange(len(commands))*.01, driver_radps=commands)
    aux = MidpointPlant(case.params, case.cg, case.positions, copy.deepcopy(cfg["physical"]))
    aux.environment = ResearchEnvironment(cfg)
    initial = case.warm["states"][0]
    state_vector = initial[:13].copy()
    plant = MidpointSimulationPlant(params=case.params, rotor_model=aux,
        initial_rotor_state=RotorState(initial[13:17]), rotor_positions_body_m=case.positions,
        dynamics=RigidBodyDynamics(), environment=aux, prepared_rotor_wrench=True)
    clock = SimulationClock(dt_physics_s=dt, dt_control_s=.01, dt_sensor_s=.01, duration_s=15.37)
    integrator = RungeKutta4Integrator()
    records, dense, knots, actual_commands = [], [], [], []
    energy = 0.; abort = None
    while not clock.finished:
        step = clock.current_step(); t = step.time_s
        state = QuadState.from_vector(state_vector)
        if clock.is_control_step():
            k = round(t/.01)
            u = commands[k]
            if controller is not None:
                try:
                    u = controller(k, np.r_[state_vector, plant.rotor_state.rotor_speed_radps, aux.tail_w], u)
                except Exception as exc:
                    abort = "feedback_failure: " + repr(exc)
                    (out/"feedback_error.txt").write_text(traceback.format_exc(), encoding="utf-8")
                    break
            if not np.isfinite(u).all() or np.min(u)<-1e-9:
                raise ValueError("nonfinite or negative requested motor speed")
            command = RotorCommand(np.maximum(u[:4], 0.)**2)
            aux.command = aux.kt[4]*max(0., u[4])**2
            knots.append(np.r_[state_vector, plant.rotor_state.rotor_speed_radps, aux.tail_w])
            actual_commands.append(u.copy())
        held = plant.advance_input(step, state_vector, command)
        rotor = held.rotor_forces
        aux.advance(dt, t, state, rotor)
        torque = np.cross(case.positions, np.column_stack([np.zeros(4),np.zeros(4),rotor.thrust_N])).sum(axis=0)
        torque[2] += rotor.total_yaw_torque_body_Nm
        power = float(np.sum(rotor.drag_torque_Nm*aux.mid[:4]))
        dense.append(np.r_[t,state_vector,plant.rotor_state.rotor_speed_radps,command.rotor_speed_squared_radps2,
                           rotor.total_thrust_N,torque,power,energy])
        if clock.is_control_step():
            phase, theta, rate, accel = phase_reference(t, cfg)
            ref = axis_reference(theta, rate, accel, state, cfg["motion"]["axis_world"])
            records.append(dict(time_s=t, phase=phase, **{f"x{i}":float(x) for i,x in enumerate(state_vector)},
                theta_ref_deg=float(np.rad2deg(theta)),
                attitude_tracking_error_deg=attitude_distance_deg(state.attitude_wb,ref.q_ref_wb),
                rate_tracking_error_radps=float(np.linalg.norm(state.angular_velocity_body_radps-ref.omega_ref_ff_body_radps)),
                body_rate_radps=float(np.linalg.norm(state.angular_velocity_body_radps)),
                position_error_m=float(np.linalg.norm(state.position_world_m-np.array([0,0,8]))),
                speed_mps=float(np.linalg.norm(state.velocity_world_mps)),
                attitude_upright_error_deg=attitude_distance_deg(state.attitude_wb,np.array([1.,0,0,0]))))
        state_vector = integrator.step(derivative=lambda y:plant.state_derivative(step,y,held), state=state_vector,dt_s=dt).state
        energy += power*dt; clock.advance()
        if state_vector[2]<=0:
            abort="ground_plane_reached"; break
    knots.append(np.r_[state_vector,plant.rotor_state.rotor_speed_radps,aux.tail_w])
    dense=np.asarray(dense); knots=np.asarray(knots)
    np.savez_compressed(out/"physics.npz",samples=dense)
    np.savez_compressed(out/"control_states.npz",time_s=np.r_[np.arange(len(knots)-1)*.01,clock.time_s],states=knots)
    with (out/"control.csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
    aux.save(out)
    if controller is not None:
        np.savez_compressed(out/"commands.npz", time_s=np.arange(len(actual_commands))*.01, driver_radps=np.asarray(actual_commands))
    summary=summarize(records,dense,state_vector,cfg,aux,abort)
    if controller is not None:
        summary["semantics"] = "Original Python plant, archived feedforward plus TVLQR feedback; ideal state, simulation only"
    write(out/"summary.json",summary)
    return summary,knots


def trajectory_difference(a,b):
    a,b=np.asarray(a),np.asarray(b)
    q=a[:,6:10]/np.linalg.norm(a[:,6:10],axis=1)[:,None]
    r=b[:,6:10]/np.linalg.norm(b[:,6:10],axis=1)[:,None]
    return dict(position_m=float(np.linalg.norm(a[:,:3]-b[:,:3],axis=1).max()),
        velocity_mps=float(np.linalg.norm(a[:,3:6]-b[:,3:6],axis=1).max()),
        attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(np.abs((q*r).sum(axis=1)),0,1))).max()),
        body_rate_radps=float(np.linalg.norm(a[:,10:13]-b[:,10:13],axis=1).max()),
        motor_radps=float(np.abs(a[:,13:]-b[:,13:]).max()))


def preflight(out):
    results=[]
    for vehicle in "ABC":
        c=Case(vehicle); data=archived(vehicle)
        end,p,h,e=c.f10.mapaccum(1537)(data["states"][0,:c.nx],data["commands"][:,:c.nr].T)
        states=np.vstack([data["states"][0,:c.nx],np.asarray(end).T])
        difference=trajectory_difference(states,data["states"][:,:c.nx])
        energy_error=abs(float(ca.sum2(e))-data["energy_J"])
        z=ca.MX.sym("z",c.nx+c.nr)
        xx,pp,_,_=c.f10(z[:c.nx]*ca.DM(c.scale),z[c.nx:]*1000)
        yy=ca.vertcat(xx/ca.DM(c.scale),pp/300)
        jfun=ca.Function("j",[z],[yy,ca.jacobian(yy,z)])
        zz=np.r_[data["states"][283,:c.nx]/c.scale,data["commands"][283,:c.nr]/1000]
        val,jac=jfun(zz);jac=np.asarray(jac)
        fd=np.column_stack([(np.asarray(jfun(zz+np.eye(len(zz))[i]*1e-6)[0]).ravel()-np.asarray(jfun(zz-np.eye(len(zz))[i]*1e-6)[0]).ravel())/2e-6 for i in range(len(zz))])
        jac_error=float(np.max(np.abs(jac-fd)))
        hessian,gradient=ca.hessian(ca.sum1(yy),z)
        hfun=ca.Function("hessian_check",[z],[gradient,hessian])
        hh=np.asarray(hfun(zz)[1])
        hfd=np.column_stack([(np.asarray(hfun(zz+np.eye(len(zz))[i]*1e-6)[0]).ravel()-np.asarray(hfun(zz-np.eye(len(zz))[i]*1e-6)[0]).ravel())/2e-6 for i in range(len(zz))])
        herror=float(np.max(np.abs(hh-hfd)))
        passed=difference["position_m"]<1e-5 and difference["attitude_deg"]<1e-4 and difference["body_rate_radps"]<1e-6 and difference["motor_radps"]<1e-8 and energy_error<1e-6 and jac_error<1e-5 and herror<1e-4 and np.isfinite(hh).all()
        results.append(dict(vehicle=vehicle,full_archived_rollout=difference,energy_error_J=energy_error,jacobian_max_abs_error=jac_error,hessian_max_abs_error=herror,passed=bool(passed)))
        print(json.dumps(results[-1]),flush=True)
    # Independent original plant / old acceptance reproduction, not symbolic self-test.
    b=Case("B"); summary,states=replay(b,b.warm["commands"],out/"B_original_plant_replay")
    legacy=b.warm["summary"]
    metric_keys=["motion_max_tracking_error_deg","motion_max_rate_error_radps","max_altitude_loss_m","model_electric_energy_J"]
    check=dict(same_checks=summary["checks"]==legacy["checks"],
               metric_differences={k:abs(summary[k]-legacy[k]) for k in metric_keys},
               states=trajectory_difference(states,b.warm["states"]))
    passed=all(r["passed"] for r in results) and check["same_checks"] and max(check["metric_differences"].values())<1e-5
    # Exercise IPOPT availability and the full problem's symbolic construction before flights.
    scalar=ca.SX.sym("z");solver=ca.nlpsol("smoke","ipopt",{"x":scalar,"f":(scalar-2)**2},{"ipopt.print_level":0,"print_time":False})
    smoke=float(solver(x0=0)["x"]);passed=passed and abs(smoke-2)<1e-8
    verification=dict(passed=bool(passed),symbolic_checks=results,original_replay=check,ipopt_scalar_solution=smoke,new_flights=False)
    write(out/"physical_verification.json",verification)
    opt,*_=b.build_problem(0)
    verification.update(B_problem_variables=int(opt.nx),B_problem_constraints=int(opt.ng))
    write(out/"verification.json",verification)
    assert passed,"offline transcription preflight failed; stop optimization"


def solve_case(vehicle,seed,out):
    assert read(ROOT/"runs/offline_pitch_preflight_v3/verification.json")["passed"]
    c=Case(vehicle); start=time.monotonic()
    opt,X,U,obj,defects=c.build_problem(seed)
    settings=c.plan["optimizer"]
    ipopt=dict(print_level=4,max_iter=settings["max_iter"],max_cpu_time=settings["max_cpu_time_s"],tol=settings["tol"],constr_viol_tol=settings["constr_viol_tol"],
               acceptable_iter=0,hessian_approximation=settings["hessian_approximation"],mu_strategy=settings.get("mu_strategy","monotone"),bound_relax_factor=0.,honor_original_bounds="yes")
    opt.solver("ipopt",{"print_time":False,"detect_simple_bounds":settings.get("detect_simple_bounds",False)},ipopt)
    progress=[]
    def callback(i):
        if i%10==0:
            row=dict(iteration=int(i),objective=float(opt.debug.value(obj)),elapsed_s=time.monotonic()-start)
            progress.append(row);write(out/"progress.json",progress)
            print(json.dumps(row),flush=True)
    opt.callback(callback)
    solved=False
    try:
        solution=opt.solve();solved=True
    except RuntimeError:
        (out/"solver_error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        solution=opt.debug
    xs=np.asarray(solution.value(X)).T
    us=np.asarray(solution.value(U)).T
    defect=float(np.max(np.abs(solution.value(defects))))
    stats=opt.stats()
    # IPOPT numeric history is retained alongside its return status.
    clean=lambda x: x.tolist() if isinstance(x,np.ndarray) else (x.item() if isinstance(x,np.generic) else x)
    (out/"solver_stats.json").write_text(json.dumps(stats,default=clean,indent=2),encoding="utf-8")
    np.savez_compressed(out/"candidate.npz",time_s=c.times[c.begin:],states=xs,driver_radps=us)
    write(out/"candidate.json",dict(vehicle=vehicle,seed=seed,solver_success=solved,return_status=stats["return_status"],
        iterations=int(stats.get("iter_count",-1)),elapsed_s=time.monotonic()-start,objective=float(solution.value(obj)),max_scaled_defect=defect))
    commands=c.warm["commands"].copy()
    commands[c.begin:,:c.nr]=us
    summary,states=replay(c,commands,out/"replay")
    diff=trajectory_difference(xs,states[c.begin:,:c.nx]) if len(states)==1538 else None
    prediction_ok=bool(diff is not None and diff["position_m"]<=.001 and diff["velocity_mps"]<=.001 and diff["attitude_deg"]<=.01 and diff["body_rate_radps"]<=.001 and diff["motor_radps"]<=.001)
    target=c.xwarm[250]; actual=states[250] if len(states)>250 else np.full(18,1e9)
    guard=dict(position_m=float(np.linalg.norm(actual[:3]-target[:3])),velocity_mps=float(np.linalg.norm(actual[3:6]-target[3:6])),
        attitude_deg=attitude_distance_deg(actual[6:10],target[6:10]),body_rate_radps=float(np.linalg.norm(actual[10:13]-target[10:13])))
    guard_ok=guard["position_m"]<=.02+1e-6 and guard["velocity_mps"]<=.02+1e-6 and guard["attitude_deg"]<=.5+1e-5 and guard["body_rate_radps"]<=.02+1e-6
    validated=summary["passed"] and prediction_ok and guard_ok and summary["power_governor_steps"]==0 and summary["driver_clipped_steps"]==0
    result=dict(vehicle=vehicle,seed=seed,solver_success=solved,return_status=stats["return_status"],
        trajectory_passed=summary["passed"],validated_candidate=bool(validated),prediction_comparison=diff,
        preparation_guard=guard,preparation_guard_passed=bool(guard_ok),max_scaled_defect=defect,
        **{k:summary[k] for k in ["motion_max_tracking_error_deg","motion_max_rate_error_radps","brake_late_max_rate_radps","tail_peak_N","tail_impulse_Ns","model_electric_energy_J","peak_model_electric_W","power_governor_steps","driver_clipped_steps"]})
    write(out/"result.json",result);print(json.dumps(result),flush=True)


def main():
    ap=argparse.ArgumentParser();ap.add_argument("stage",choices=["preflight","solve","half"])
    ap.add_argument("--vehicle",choices=list("ABC"));ap.add_argument("--seed",type=int,choices=[0,1]);ap.add_argument("--candidate",type=Path);ap.add_argument("--out",type=Path,required=True)
    args=ap.parse_args();out=args.out;out.mkdir(parents=True,exist_ok=False)
    manifest=dict(status="running",stage=args.stage,vehicle=args.vehicle,seed=args.seed,
        python=sys.version,casadi=ca.__version__,numpy=np.__version__,physics_dt_s=.0005 if args.stage=="half" else .001,
        source_worktree_commit=subprocess.check_output(["git","rev-parse","HEAD"],cwd=REPO,text=True).strip())
    write(out/"manifest.json",manifest);snapshot(out)
    try:
        if args.stage=="preflight":preflight(out)
        elif args.stage=="solve":solve_case(args.vehicle,args.seed,out)
        else:
            c=Case(args.vehicle);u=np.load(args.candidate/"replay/commands.npz")["driver_radps"]
            s,x=replay(c,u,out/"replay",dt=.0005)
            left=np.load(args.candidate/"replay/control_states.npz")["states"]
            write(out/"result.json",dict(vehicle=args.vehicle,candidate=str(args.candidate),same_pass_classification=s["passed"]==read(args.candidate/"replay/summary.json")["passed"],summary=s,difference=trajectory_difference(left,x)))
        manifest["status"]="completed"
    except Exception:
        manifest["status"]="failed";(out/"error.txt").write_text(traceback.format_exc(),encoding="utf-8");raise
    finally:write(out/"manifest.json",manifest)


if __name__=="__main__":main()
