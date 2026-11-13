"""Bounded preparation/braking study, replayed by the original Python plant."""
import os
for _name in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:
    os.environ[_name]='1'
import argparse
import copy
import hashlib
import json
import subprocess
import sys
import time
import traceback
import zipfile
from pathlib import Path
import numpy as np
import casadi as ca
from prespin_braking_model import Problem,reference
from offline_pitch_model import ROOT,REPO,read,write
from offline_pitch_run import trajectory_difference
from core.state import QuadState
from simulation.clock import SimulationClock
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import RotorCommand,RotorState
from experiments.tail_auxiliary.midpoint_response import MidpointPlant,MidpointSimulationPlant
from experiments.tail_auxiliary.maneuver_baseline import ResearchEnvironment


def snapshot(out):
    paths={Path(__file__).resolve(),ROOT/'src/prespin_braking_model.py',ROOT/'src/offline_pitch_model.py',ROOT/'src/offline_pitch_run.py'}
    for module in list(sys.modules.values()):
        f=getattr(module,'__file__',None)
        if f:
            p=Path(f).resolve()
            if p.suffix=='.py' and p.is_relative_to(REPO):paths.add(p)
    inputs=[ROOT/'configs/prespin_braking_plan.json',ROOT/'configs/offline_pitch_plan.json',ROOT/'requirements.lock.txt']
    batch=ROOT/'runs/focused_pitch_middle_v1'
    inputs += [batch/'protocol.json',batch/'quad_params.yaml']
    for v in 'AB':
        inputs += [batch/f'focused_pitch_middle_{v}'/n for n in ['physics.npz','midpoint_physics.npz','actuator_physics.npz','summary.json']]
    hashes={}
    with zipfile.ZipFile(out/'source_and_inputs.zip','w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(paths|set(inputs)):
            data=p.read_bytes();name=p.relative_to(ROOT).as_posix()
            z.writestr(name,data);hashes[name]=hashlib.sha256(data).hexdigest()
    write(out/'source_hashes.json',hashes)
    write(out/'plan.json',read(ROOT/'configs/prespin_braking_plan.json'))


def angle_deg(q,r):
    q=q/np.linalg.norm(q,axis=1)[:,None];r=r/np.linalg.norm(r,axis=1)[:,None]
    return np.rad2deg(2*np.arccos(np.clip(np.abs(np.sum(q*r,axis=1)),0,1)))


def metrics(problem,t,x,aux,dt,abort):
    q,rate,_,pv=reference(t,problem.T,problem.c.params.environment.gravity_mps2)
    pre=t<=.3+1e-10;brake=(t>.3+1e-10)&(t<.3+problem.T-1e-10);hold=t>=.3+problem.T-1e-10
    # Missing phases cannot pass, even after an early abort.
    mx=lambda a,mask:float(np.max(a[mask])) if np.any(mask) else None
    mn=lambda a,mask:float(np.min(a[mask])) if np.any(mask) else None
    prep=dict(position_m=mx(np.linalg.norm(x[:,:3]-pv[:,:3],axis=1),pre),
        velocity_mps=mx(np.linalg.norm(x[:,3:6]-pv[:,3:],axis=1),pre),
        attitude_deg=mx(angle_deg(x[:,6:10],q),pre),
        body_rate_radps=mx(np.linalg.norm(x[:,10:13]-[0,2,0],axis=1),pre))
    braking=dict(min_pitch_rate_radps=mn(x[:,11],brake),max_pitch_rate_radps=mx(x[:,11],brake),
        max_side_rate_radps=mx(np.linalg.norm(x[:,[10,12]],axis=1),brake))
    held=dict(max_total_rate_radps=mx(np.linalg.norm(x[:,10:13],axis=1),hold),max_attitude_error_deg=mx(angle_deg(x[:,6:10],q),hold))
    a=np.asarray(aux.extra_rows);power=a[:,16:21].sum(axis=1);pt=a[:,0]
    energies=dict(preparation_J=float(power[pt<.3-1e-10].sum()*dt),
        braking_J=float(power[(pt>=.3-1e-10)&(pt<.3+problem.T-1e-10)].sum()*dt),
        hold_J=float(power[pt>=.3+problem.T-1e-10].sum()*dt))
    whole=dict(min_altitude_m=float(x[:,2].min()),max_horizontal_m=float(np.linalg.norm(x[:,:2],axis=1).max()),
        max_speed_mps=float(np.linalg.norm(x[:,3:6],axis=1).max()),peak_model_electric_W=float(power.max()),
        power_governor_steps=int(np.sum(a[:,-3]<1-1e-8)),driver_clipped_steps=int(np.sum(a[:,-2]>0)))
    checks=dict(completed=abort is None and abs(t[-1]-problem.duration)<1e-9,
        preparation_tube=all(prep[k]<=lim+1e-9 for k,lim in dict(position_m=.005,velocity_mps=.01,attitude_deg=.3,body_rate_radps=.02).items()),
        braking=bool(np.any(brake) and braking['min_pitch_rate_radps']>=-.02-1e-9 and braking['max_pitch_rate_radps']<=2.05+1e-9 and braking['max_side_rate_radps']<=.05+1e-9),
        held_attitude=bool(np.any(hold) and held['max_attitude_error_deg']<=np.rad2deg(.02)+1e-8),
        held_rate=bool(np.any(hold) and held['max_total_rate_radps']<=.05+1e-9),
        altitude=whole['min_altitude_m']>=7.5-1e-9,horizontal=whole['max_horizontal_m']<=.6+1e-9,speed=whole['max_speed_mps']<=2+1e-9,
        power=whole['peak_model_electric_W']<=300+1e-8,no_governor=whole['power_governor_steps']==0,no_clipping=whole['driver_clipped_steps']==0)
    checks={k:bool(v) for k,v in checks.items()}
    entry=x[int(round(.3/dt))].tolist() if len(x)>int(round(.3/dt)) else None
    initial_ke=.5*aux.J*x[0,13:]**2;final_ke=.5*aux.J*x[-1,13:]**2
    return dict(passed=all(checks.values()),checks=checks,preparation=prep,braking=braking,hold=held,whole=whole,
        phase_energy=energies,model_electric_energy_J=float(aux.electric_energy),physics_steps=len(a),abort_reason=abort,
        brake_entry_state=entry,brake_entry_tail_thrust_N=float(aux.kt[4]*entry[17]**2) if entry else None,
        initial_rotor_kinetic_energy_J=initial_ke.tolist(),final_rotor_kinetic_energy_J=final_ke.tolist(),
        tail_peak_midpoint_thrust_N=float(max(r[2] for r in aux.rows)),
        semantics='Actual original Python 3D plant, finite preparation/braking/hold open-loop simulation; no hardware or feedback validation')


def replay(problem,commands,out,dt=.001,control_dt=.01):
    out.mkdir(exist_ok=False);c=problem.c;cfg=copy.deepcopy(c.cfg)
    cfg.update(physics_dt_s=dt,duration_s=problem.duration)
    ncommands=round(problem.duration/control_dt)
    assert len(commands)==ncommands
    write(out/'conditions.json',dict(study_plan=problem.plan,vehicle=problem.v,brake_window_s=problem.T,
        initial_state=problem.initial.tolist(),original_cfg=cfg,vehicle_metadata=c.meta,
        control_dt_s=control_dt,
        execution='Explicit saved held drivers with stated control_dt_s. Original task reference/controller fields in inherited cfg are inactive. No feedback, resets, external body support or free tail pre-spin.'))
    u=np.zeros((ncommands,5));u[:,:commands.shape[1]]=commands
    np.savez_compressed(out/'commands.npz',time_s=np.arange(ncommands)*control_dt,driver_radps=u)
    aux=MidpointPlant(c.params,c.cg,c.positions,copy.deepcopy(cfg['physical']));aux.environment=ResearchEnvironment(cfg)
    state=problem.initial[:13].copy()
    plant=MidpointSimulationPlant(params=c.params,rotor_model=aux,initial_rotor_state=RotorState(problem.initial[13:17]),
        rotor_positions_body_m=c.positions,dynamics=RigidBodyDynamics(),environment=aux,prepared_rotor_wrench=True)
    clock=SimulationClock(dt_physics_s=dt,dt_control_s=control_dt,dt_sensor_s=control_dt,duration_s=problem.duration)
    integrator=RungeKutta4Integrator();times=[];states=[];abort=None
    while not clock.finished:
        step=clock.current_step();t=step.time_s
        times.append(t);states.append(np.r_[state,plant.rotor_state.rotor_speed_radps,aux.tail_w])
        if clock.is_control_step():
            driver=u[round(t/control_dt)]
            if not np.isfinite(driver).all() or driver.min()<-1e-9:
                abort='invalid_requested_driver';break
            command=RotorCommand(np.maximum(driver[:4],0)**2);aux.command=aux.kt[4]*max(0.,driver[4])**2
        try:
            held=plant.advance_input(step,state,command)
            aux.advance(dt,t,QuadState.from_vector(state),held.rotor_forces)
            state=integrator.step(derivative=lambda y:plant.state_derivative(step,y,held),state=state,dt_s=dt).state
        except Exception:
            abort='plant_exception';(out/'plant_error.txt').write_text(traceback.format_exc(),encoding='utf-8');break
        clock.advance()
        if not np.isfinite(state).all() or state[2]<=0:
            abort='nonfinite_or_ground';break
    times.append(clock.time_s);states.append(np.r_[state,plant.rotor_state.rotor_speed_radps,aux.tail_w])
    times=np.asarray(times);states=np.asarray(states)
    np.savez_compressed(out/'physics.npz',time_s=times,states=states)
    select=np.flatnonzero(np.abs(times/control_dt-np.round(times/control_dt))<1e-8)
    np.savez_compressed(out/'control_states.npz',time_s=times[select],states=states[select]);aux.save(out)
    if not len(aux.extra_rows):
        result=dict(passed=False,checks={'completed':False},abort_reason=abort)
    else:result=metrics(problem,times,states,aux,dt,abort)
    write(out/'summary.json',result)
    return result,states[select]


def evaluate_prediction(predicted,actual):
    diff=trajectory_difference(predicted,actual[:,:predicted.shape[1]]) if len(predicted)==len(actual) else None
    limits=dict(position_m=.001,velocity_mps=.001,attitude_deg=.01,body_rate_radps=.001,motor_radps=.001)
    return diff,bool(diff is not None and all(diff[k]<=v for k,v in limits.items()))


def preflight(out):
    rows=[]
    for v in 'ABC':
        p=Problem(v,.04);o,*_=p.build(0)
        u=np.tile(p.initial[13:],(p.N,1));summary,x=replay(p,u,out/v)
        predicted=[p.initial]
        for uk in u:predicted.append(np.asarray(p.interval(predicted[-1],uk)[0]).ravel())
        diff,ok=evaluate_prediction(np.asarray(predicted),x)
        # Constant hover-trim thrust and pure pitch: analytic prep solution is independent of CasADi.
        prep=summary['preparation'];analytic_ok=prep['position_m']<1e-8 and prep['velocity_mps']<1e-8 and prep['attitude_deg']<1e-4 and prep['body_rate_radps']<1e-8
        rows.append(dict(vehicle=v,variables=int(o.nx),constraints=int(o.ng),prediction=diff,analytic_preparation=prep,
            passed=bool(ok and analytic_ok),constant_driver_task_passed=summary['passed']))
    # B and C zero-tail transition and cost embedding, including nonzero pitch rate.
    b=Problem('B',.04);c=Problem('C',.04);xb,ub=b.warm(0)
    embedding=0.;power_error=0.
    for k in [0,30,31,34,53]:
        rb=b.interval(xb[k],ub[k]);rc=c.interval(np.r_[xb[k],0],np.r_[ub[k],0])
        embedding=max(embedding,float(np.max(np.abs(np.asarray(rb[0]).ravel()-np.asarray(rc[0]).ravel()[:17]))))
        power_error=max(power_error,float(np.max(np.abs(np.asarray(rb[2])-np.asarray(rc[2])))))
    verification=dict(passed=bool(all(r['passed'] for r in rows) and embedding<1e-10 and power_error<1e-10),
        cases=rows,embedding_state_error=embedding,embedding_power_error_W=power_error,
        note='Constant driver intentionally does not brake. Its full-task failures are preserved, and not counted as candidate solves.')
    write(out/'verification.json',verification);print(json.dumps(verification),flush=True)
    assert verification['passed'],'short-task preflight failed; do not optimize'


def solve(p,seed,out,B=None):
    start=time.monotonic();o,X,U,obj,defect=p.build(seed,B)
    settings=p.plan['solver'];opts={k:settings[k] for k in ['max_iter','tol','constr_viol_tol','hessian_approximation','mu_strategy']}
    opts.update(max_cpu_time=settings['max_cpu_time_s'],print_level=3,acceptable_iter=0,bound_relax_factor=0.,honor_original_bounds='yes')
    o.solver('ipopt',{'print_time':False,'detect_simple_bounds':False},opts)
    progress=[]
    def callback(i):
        if i%10==0:
            row=dict(iteration=int(i),objective=float(o.debug.value(obj)),elapsed_s=time.monotonic()-start)
            progress.append(row);write(out/'progress.json',progress);print(json.dumps(row),flush=True)
    o.callback(callback);success=False
    try:sol=o.solve();success=True
    except RuntimeError:
        (out/'solver_error.txt').write_text(traceback.format_exc(),encoding='utf-8');sol=o.debug
    xs=np.asarray(sol.value(X)).T;us=np.asarray(sol.value(U)).T;stats=o.stats()
    clean=lambda x:x.tolist() if isinstance(x,np.ndarray) else (x.item() if isinstance(x,np.generic) else x)
    (out/'solver_stats.json').write_text(json.dumps(stats,default=clean,indent=2),encoding='utf-8')
    np.savez_compressed(out/'candidate.npz',time_s=np.arange(p.N+1)*.01,states=xs,driver_radps=us)
    result=dict(vehicle=p.v,brake_window_s=p.T,seed=seed,solver_success=success,return_status=stats['return_status'],
        iterations=int(stats.get('iter_count',-1)),elapsed_s=time.monotonic()-start,objective=float(sol.value(obj)),
        max_scaled_defect=float(np.max(np.abs(sol.value(defect)))))
    write(out/'candidate.json',result)
    summary,actual=replay(p,us,out/'replay')
    diff,pred_ok=evaluate_prediction(xs,actual)
    result.update(validated_candidate=bool(summary['passed'] and pred_ok),prediction_comparison=diff,
        prediction_passed=pred_ok,trajectory_passed=summary['passed'],summary=summary)
    write(out/'result.json',result);print(json.dumps(result),flush=True)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['preflight','solve','half','fallback'])
    ap.add_argument('--vehicle',choices=list('ABC'));ap.add_argument('--window',type=float,choices=[.04,.03,.02],default=.04)
    ap.add_argument('--seed',type=int,choices=[0,1],default=0);ap.add_argument('--candidate',type=Path);ap.add_argument('--B',type=Path)
    ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out;out.mkdir(parents=True,exist_ok=False)
    manifest=dict(status='running',stage=a.stage,vehicle=a.vehicle,window_s=a.window,seed=a.seed,
        python=sys.version,numpy=np.__version__,casadi=ca.__version__,
        physics_source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip())
    write(out/'manifest.json',manifest);snapshot(out)
    try:
        if a.stage=='preflight':preflight(out)
        else:
            assert read(ROOT/'runs/prespin_braking_preflight_v2/verification.json')['passed']
            p=Problem(a.vehicle,a.window)
            if a.stage=='solve':
                B=None
                if a.B:
                    data=np.load(a.B/'candidate.npz');B=(data['states'],data['driver_radps'])
                    write(out/'B_seed_source.json',dict(path=str(a.B),result=read(a.B/'result.json'),candidate_sha256=hashlib.sha256((a.B/'candidate.npz').read_bytes()).hexdigest()))
                solve(p,a.seed,out,B)
            else:
                u=np.load(a.candidate/'replay/commands.npz')['driver_radps']
                s,x=replay(p,u,out/'replay',dt=.0005 if a.stage=='half' else .001)
                left=np.load(a.candidate/'replay/control_states.npz')['states']
                diff=trajectory_difference(left,x) if len(left)==len(x) else None
                limits=dict(position_m=.04,attitude_deg=.4,body_rate_radps=.15) if a.stage=='half' else dict(position_m=1e-10,velocity_mps=1e-10,attitude_deg=1e-4,body_rate_radps=1e-10,motor_radps=1e-10)
                ok=bool(diff and all(diff[k]<=limit for k,limit in limits.items()))
                result=dict(vehicle=a.vehicle,brake_window_s=a.window,stage=a.stage,candidate=str(a.candidate),
                    passed=bool(s['passed'] and ok),difference=diff,summary=s,
                    source_candidate_sha256=hashlib.sha256((a.candidate/'candidate.npz').read_bytes()).hexdigest())
                if a.stage=='fallback':
                    np.savez_compressed(out/'candidate.npz',time_s=np.arange(p.N+1)*.01,states=x,driver_radps=u)
                    result.update(validated_candidate=result['passed'],objective=s['model_electric_energy_J']/100+1e-5*float(np.sum((u/1000)**2))/p.N)
                write(out/'result.json',result)
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
