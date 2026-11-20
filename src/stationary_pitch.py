"""Prescribed small pitch with position hold and bounded tail direction."""
import argparse
import ast
from contextlib import contextmanager
from copy import deepcopy
import hashlib
import json
import shutil
import traceback
import zipfile

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import single_axis_dynamic as legacy
from servo_response import ROOT, read, write, snapshot, load_plan as response_plan, ResponseController, forecast_tail
from single_axis_model import VectorPlant, direction
from attitude_priority import compare_steps
from core.state.quaternion import rotation_from_quaternion

ORIGINAL_METRICS = legacy.metrics


def load_plan():
    plan = response_plan(); study = read(ROOT/'configs/stationary_pitch_plan.json')
    plan['task'].update(study['task_changes'])
    plan.update(study_id=study['study_id'], pitch_study=study, budget=study['budget'])
    return plan


def pitch_reference(t, plan):
    knots = plan['pitch_study']['pitch_knots_s_deg']
    value = knots[-1][1]
    for (start, a), (end, b) in zip(knots, knots[1:]):
        if t <= end:
            value = a+(b-a)*legacy.smooth((t-start)/(end-start))
            break
    return float(np.deg2rad(value))


def pose(roll, pitch):
    return Rotation.from_euler('x', roll).as_matrix()@Rotation.from_euler('y', pitch).as_matrix()


def residual_tail_x(R, force):
    # Eliminate total body-z thrust using the world-z force equation. Thus
    # A/B inability to supply world-x force does not reduce commanded lift.
    determinant = R[0,0]*R[2,2]-R[0,2]*R[2,0]
    if R[2,2] < .5 or determinant < .5:
        raise ValueError('upright allocation geometry exceeded')
    return float((force[0]*R[2,2]-force[2]*R[0,2])/determinant)


class PitchController(ResponseController):
    def pitch_tail_thrust(self, t, requested_fx):
        return self.p.plan['task']['tail_bias_N']

    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        return requested_fx, 0.

    def command(self, t, x):
        p = self.p; plan = p.plan; task, cfg = plan['task'], plan['controller']
        start, stop = plan['pitch_study']['pitch_window_s']
        if t < start or t >= stop:
            driver, angle, log = super().command(t, x)
            return driver, angle, dict(log, mode='position_recovery')
        rp, rv, ra = legacy.reference(t, task)
        acceleration = np.clip(ra+cfg['position_gain']*(rp-x[:3])+cfg['velocity_gain']*(rv-x[3:6]),
                               -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        force = p.mass*(acceleration+np.array([0.,0.,p.g]))
        R = rotation_from_quaternion(x[6:10])
        desired_R = pose(np.arctan2(-force[1],force[2]), pitch_reference(t,plan))
        requested_fx = residual_tail_x(R, force)
        direction_fx, preview_s = requested_fx, 0.
        if p.group == 'C':
            tail = self.pitch_tail_thrust(t, requested_fx)
            direction_fx, preview_s = self.pitch_tail_direction_request(t, x, requested_fx, tail)
            limit = tail*np.sin(np.deg2rad(p.servo['command_limit_deg']))
            clipped_fx = float(np.clip(direction_fx,-limit,limit))
            angle = float(np.arcsin(clipped_fx/tail))
        elif p.group == 'L':
            tail = float(np.clip(requested_fx,0.,4.)); angle=np.pi/2; clipped_fx=tail
        else:
            tail=0.; angle=0.; clipped_fx=0.
        tail_driver = np.sqrt(tail/p.kt[4]); held_driver=np.r_[self.driver[:4],tail_driver]
        horizon=plan['response_horizon_s']
        mid,end,prediction=forecast_tail(p,x,held_driver,angle,horizon)
        dt=task['control_dt_s']
        raw_rate=Rotation.from_matrix(self.last_R.T@desired_R).as_rotvec()/dt
        blend=1-np.exp(-dt/cfg['reference_rate_filter_s'])
        self.rate_ref += blend*(raw_rate-self.rate_ref); self.last_R=desired_R
        error=.5*legacy.vee(desired_R.T@R-R.T@desired_R)
        rate_error=x[10:13]-R.T@desired_R@self.rate_ref
        wdot=-cfg['attitude_gain']*error-cfg['rate_gain']*rate_error
        decay=np.exp(-dt/2/p.taus); probe=x.copy(); probe[18:20]=mid[18:20]
        def cost(units):
            driver=np.r_[units*1000.,tail_driver]
            probe[13:18]=driver+(x[13:18]-driver)*decay
            actual_wdot,_,wrench,*_=p.angular(probe,(driver-probe[13:18])/p.taus,angle)
            return np.r_[(R@wrench[:3])[2]-force[2],.05*(actual_wdot-wdot)]
        result=least_squares(cost,np.clip(self.driver[:4]/1000.,1e-9,p.wmax[:4]/1000.-1e-9),
            bounds=(np.zeros(4),p.wmax[:4]/1000.),max_nfev=cfg['allocation_max_nfev'],
            ftol=1e-9,xtol=1e-9,gtol=1e-9)
        self.driver=np.r_[result.x*1000.,tail_driver]
        return self.driver.copy(),angle,dict(mode='prescribed_pitch',allocation_success=bool(result.success),
            allocation_residual=float(np.linalg.norm(result.fun)),nfev=int(result.nfev),
            tail_target_N=tail,desired_angle_rad=angle,reference=np.r_[rp,rv,ra],
            desired_rotation=desired_R,desired_wdot_radps2=wdot,requested_tail_x_N=requested_fx,
            direction_request_x_N=direction_fx,tail_angle_preview_s=preview_s,
            clipped_tail_x_N=clipped_fx,tail_direction_saturated=bool(abs(direction_fx-clipped_fx)>1e-8),
            desired_force_world_N=force,response_horizon_s=horizon,predicted_mid_state=mid,
            predicted_end_state=end,predictor_driver_request=held_driver,**prediction)


def metrics(plan,states,controls,records,reason):
    result=ORIGINAL_METRICS(plan,states,controls,records,reason)
    t=states[:,0]; R=Rotation.from_quat(states[:,[8,9,10,7]])
    desired=Rotation.from_euler('y',np.array([pitch_reference(time,plan) for time in t])[:,None])
    errors=np.rad2deg((desired.inv()*R).magnitude())
    start,stop=plan['pitch_study']['pitch_window_s']; mask=(t>=start-1e-10)&(t<=stop+1e-10)
    maximum=float(errors[mask].max()) if mask.any() else None
    result['max_attitude_tracking_error_deg']=maximum
    result['position_task_passed']=result['task_passed']
    result['near_level_property_not_task_gate']=result.pop('near_level_passed')
    result['checks']['prescribed_attitude']=maximum is not None and maximum<=plan['pitch_study']['max_attitude_tracking_error_deg']
    result['task_passed']=bool(all(result['checks'].values()))
    result['tail_direction_saturated_control_cycles']=sum(c.get('tail_direction_saturated',False) for c in controls)
    return result


@contextmanager
def installed():
    old=legacy.Controller,legacy.metrics
    legacy.Controller,legacy.metrics=PitchController,metrics
    try: yield
    finally: legacy.Controller,legacy.metrics=old


def archive(out,plan):
    snapshot(out,plan); hashes=read(out/'input_hashes.json')
    with zipfile.ZipFile(out/'source_snapshot.zip','a',zipfile.ZIP_DEFLATED) as z:
        for rel in ['configs/servo_response_plan.json','configs/stationary_pitch_plan.json']:
            z.write(ROOT/rel,rel); hashes[rel]=hashlib.sha256((ROOT/rel).read_bytes()).hexdigest()
    write(out/'input_hashes.json',hashes)


def static_screen(plan):
    rows=[]
    for variant in plan['pitch_study']['static']['variants']:
        group=variant[0]; p=VectorPlant(plan,group)
        for deg in plan['pitch_study']['static']['angles_deg']:
            theta=np.deg2rad(deg); R=pose(0.,theta); f=R.T@np.array([0.,0.,p.mass*p.g])
            desired_x=float(f[0]); feasible=True
            if group=='C':
                tail=float(variant[1]); limit=tail*np.sin(np.deg2rad(p.servo['command_limit_deg']))
                feasible=abs(desired_x)<=limit+1e-12; angle=float(np.arcsin(np.clip(desired_x/tail,-1,1)))
            elif group=='L':
                tail=float(np.clip(desired_x,0,4)); angle=np.pi/2
                feasible=0<=desired_x<=4
            else:
                tail=angle=0.; feasible=abs(desired_x)<1e-12
            d=direction(angle); column=np.r_[d,np.cross(p.r,d)-p.spin*p.kappa*d]
            main=np.linalg.solve(p.main_matrix[[2,3,4,5]],np.r_[f[2],0.,0.,0.]-column[[2,3,4,5]]*tail)
            wrench=p.main_matrix@main+column*tail
            bounds=bool(np.all(main>=-1e-10) and np.all(main<=p.kt[:4]*p.wmax[:4]**2+1e-10) and main.sum()<=20+1e-10)
            power=None; rhs_error=None
            if bounds:
                x=p.initial(); q=Rotation.from_matrix(R).as_quat(); x[6:10]=q[[3,0,1,2]]
                x[13:18]=np.sqrt(np.maximum(np.r_[main,tail],0)/p.kt); x[18]=angle
                dx,_=p.rhs(x,x[13:18],angle); power=float(dx[20]); rhs_error=float(np.max(np.abs(dx[3:20])))
            passed=bool(feasible and bounds and power is not None and power<=300 and np.max(np.abs(wrench[:3]-f))<1e-9)
            rows.append(dict(variant=variant,pitch_deg=deg,required_tail_body_x_N=desired_x,tail_thrust_N=tail,
                tail_angle_deg=float(np.rad2deg(angle)),main_thrusts_N=main.tolist(),direction_feasible=bool(feasible),
                motor_bounds=bounds,power_W=power,force_residual_N=float(np.max(np.abs(wrench[:3]-f))),
                torque_residual_Nm=float(np.max(np.abs(wrench[3:]))),static_rhs_error=rhs_error,feasible=passed))
    return rows


def preflight(plan,out):
    hashes=read(ROOT/'runs/reciprocal_mismatch_v1/input_hashes.json')
    keys=[k for k in hashes if k.startswith('quadcontrol_worktree/') or k in
          ['src/single_axis_model.py','src/single_axis_dynamic.py','src/servo_response.py','src/attitude_priority.py']]
    unchanged={k:hashlib.sha256((ROOT/k).read_bytes()).hexdigest()==hashes[k] for k in keys}
    screen=static_screen(plan); write(out/'static_screen.json',screen)
    algebra=[]
    for roll in [-.1,0.,.1]:
        for pitch in [-.25,0.,.25]:
            R=pose(roll,pitch)
            for fx in [-2.,0.,2.]:
                F=np.array([fx,0.,10.5]); tail_x=residual_tail_x(R,F)
                body_z=(F[2]-R[2,0]*tail_x)/R[2,2]
                rebuilt=R@np.array([tail_x,0.,body_z])
                algebra.append(float(np.max(np.abs(rebuilt[[0,2]]-F[[0,2]]))))
    checks=dict(unchanged=all(unchanged.values()),world_xz_identity=max(algebra)<1e-12,
        C2_endpoint_static=all(next(r for r in screen if r['variant']=='C2' and r['pitch_deg']==a)['feasible'] for a in [-10,10]),
        pitch_knots=all(abs(np.rad2deg(pitch_reference(t,plan))-deg)<1e-10 for t,deg in plan['pitch_study']['pitch_knots_s_deg']))
    checks={k:bool(v) for k,v in checks.items()}
    write(out/'preflight.json',dict(passed=all(checks.values()),checks=checks,unchanged_hashes=unchanged,
        max_xz_error_N=max(algebra),static_samples=len(screen)))
    print(json.dumps(dict(preflight=checks,static_C2_10deg=[r for r in screen if r['variant']=='C2' and abs(r['pitch_deg'])==10])),flush=True)
    if not all(checks.values()): raise RuntimeError('preflight failed; no full flights')


def recover_first(source,out,case):
    """Reuse complete raw A flight after an output-only metrics exception."""
    old=source/'A_1ms'
    if (old/'error.txt').exists(): raise RuntimeError('A physics aborted; cannot claim complete reuse')
    data=np.load(old/'trajectory.npz')['samples']; act=np.load(old/'actuators.npz')['samples']
    if len(act)!=12000 or abs(data[-1,0]-case['task']['end_s'])>1e-10:
        raise RuntimeError('recovery requires saved complete original flight')
    with zipfile.ZipFile(source/'source_snapshot.zip') as z:
        prior=ast.parse(z.read('src/stationary_pitch.py').decode('utf-8'))
    current=ast.parse((ROOT/'src/stationary_pitch.py').read_text(encoding='utf-8'))
    names=['PitchController','pitch_reference','pose','residual_tail_x','load_plan']
    for name in names:
        a=next(n for n in prior.body if getattr(n,'name',None)==name)
        b=next(n for n in current.body if getattr(n,'name',None)==name)
        if ast.dump(a)!=ast.dump(b): raise RuntimeError('controller/reference changed; reuse invalid')
    rows=read(old/'controls.json')
    records=[dict(power_peak_W=float(r[12]),servo_energy_J=float(r[17]),coupling_energy_J=float(r[18]),
        torque_peak_Nm=float(r[14]),fraction=float(r[15]),clipped=bool(r[16])) for r in act]
    summary=metrics(case,data,rows,records,None)
    summary.update(group='A',slow=False,physics_dt_s=.001)
    out.mkdir(exist_ok=False)
    for name in ['trajectory.npz','actuators.npz','controls.json','vehicle.json']:
        shutil.copy2(old/name,out/name)
    write(out/'summary.json',summary)
    write(out/'reuse.json',dict(source=old.relative_to(ROOT).as_posix(),new_physical_flight=False,
        unchanged_ast=names,reason='Batch angles reshape for SciPy metrics only; raw complete flight copied unchanged'))
    return summary


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--out',required=True)
    parser.add_argument('--reuse-first',default=None); args=parser.parse_args()
    plan=load_plan(); out=ROOT/args.out; out.mkdir(exist_ok=False); archive(out,plan)
    manifest=dict(status='running',new_physical_flights=0,reused_physical_flights=0,max_flights=12); write(out/'manifest.json',manifest)
    results=[]; refinement={}
    try:
        if args.reuse_first:
            source=ROOT/args.reuse_first
            assert read(source/'preflight.json')['passed']
            for filename in ['preflight.json','static_screen.json']:
                shutil.copy2(source/filename,out/filename)
            write(out/'preflight_reuse.json',dict(source=args.reuse_first,reason='Same conditions and controller; metrics array reshape only'))
        else:
            preflight(plan,out)
        with installed():
            for spec in plan['pitch_study']['cases']:
                case=deepcopy(plan); case['case']=spec; case['response_horizon_s']=spec['horizon_s']; name=spec['name']+'_1ms'
                if args.reuse_first and spec['name']=='A':
                    s=recover_first(ROOT/args.reuse_first,out/name,case); manifest['reused_physical_flights']+=1
                else:
                    s=legacy.flight(case,out/name,spec['group'],.001,spec['slow']); manifest['new_physical_flights']+=1
                write(out/name/'case_plan.json',case)
                results.append(dict(s,case=name))
                write(out/'summaries.json',results); write(out/'manifest.json',manifest)
            for spec,first in zip(plan['pitch_study']['cases'],results.copy()):
                if not first['task_passed']:
                    refinement[spec['name']]=dict(passed=False,status='not_run',reason='combined task failed'); continue
                case=deepcopy(plan); case['case']=spec; case['response_horizon_s']=spec['horizon_s']; name=spec['name']+'_0p5ms'
                s=legacy.flight(case,out/name,spec['group'],.0005,spec['slow']); write(out/name/'case_plan.json',case)
                results.append(dict(s,case=name)); manifest['new_physical_flights']+=1
                refinement[spec['name']]=compare_steps(plan,out/(spec['name']+'_1ms'),out/name)
                refinement[spec['name']]['half_task_passed']=s['task_passed']
                write(out/'summaries.json',results); write(out/'refinement.json',refinement); write(out/'manifest.json',manifest)
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed'; (out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8'); raise
    finally:
        write(out/'manifest.json',manifest); write(out/'refinement.json',refinement)
    print(json.dumps(manifest),flush=True)


if __name__=='__main__': main()
