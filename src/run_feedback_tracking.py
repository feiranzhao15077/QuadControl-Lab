"""Auditable local-feedback checks and original-plant experiments."""
import argparse
import os
for thread_name in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:
    os.environ[thread_name]='1'
import hashlib
import json
import subprocess
import sys
import traceback
import zipfile
from pathlib import Path
import numpy as np
from feedback_tracking import Tracker, local_error, predicted_power
from offline_pitch_model import ROOT, REPO, read, write
from offline_pitch_run import replay, trajectory_difference
from analyze_offline_pitch import preparation_guard
from experiments.tail_auxiliary.midpoint_response import motor_interval


def snapshot(out):
    paths={Path(__file__).resolve()}
    for module in list(sys.modules.values()):
        file=getattr(module,'__file__',None)
        if file:
            p=Path(file).resolve()
            if p.suffix=='.py' and (p.is_relative_to(REPO) or p.parent==ROOT/'src'):paths.add(p)
    hashes={}
    with zipfile.ZipFile(out/'source_snapshot.zip','w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(paths):
            name=str(p.relative_to(ROOT));data=p.read_bytes();z.writestr(name,data)
            hashes[name]=hashlib.sha256(data).hexdigest()
    write(out/'source_hashes.json',hashes)
    (out/'plan.json').write_bytes((ROOT/'configs/feedback_tracking_plan.json').read_bytes())
    inputs=[ROOT/'configs/offline_pitch_plan.json',ROOT/'runs/focused_pitch_middle_v1/protocol.json',ROOT/'runs/focused_pitch_middle_v1/quad_params.yaml']
    for name in read(out/'plan.json')['references'].values():
        folder=ROOT/'runs'/name
        inputs += [folder/'replay/control_states.npz',folder/'replay/commands.npz',folder/'source_hashes.json']
    inputs += [ROOT/'runs/offline_pitch_embedding_v1/audit.json']
    gain_folder=ROOT/'runs/feedback_tracking_preflight_v1'
    if out.resolve()!=gain_folder.resolve():
        inputs += [gain_folder/f'{v}_gains.npz' for v in 'ABC']+[gain_folder/'verification.json']
    write(out/'input_hashes.json',{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs})


def preflight(out):
    results=[]
    for vehicle in 'ABC':
        t=Tracker(vehicle);stats=t.build_gains();errors=[];sign_errors=[];power_errors=[]
        for k in [285,700]:
            c=t.case;nr=c.nr;ne=t.ne
            def fun(zz):return np.asarray(t.linear(t.x[k],t.u[k,:nr],t.x[k+1],zz[:ne],zz[ne:])[0]).ravel()
            z=np.zeros(ne+nr);_,A,B=t.linear(t.x[k],t.u[k,:nr],t.x[k+1],z[:ne],z[ne:])
            jac=np.c_[np.asarray(A),np.asarray(B)]
            fd=np.column_stack([(fun(z+np.eye(len(z))[i]*1e-6)-fun(z-np.eye(len(z))[i]*1e-6))/2e-6 for i in range(len(z))])
            errors.append(float(np.abs(jac-fd).max()))
            pert=t.x[k].copy();pert[:6]+=np.array([.01,-.02,.03,.04,-.02,.01]);pert[7]+=.001
            flip=pert.copy();flip[6:10]*=-1
            sign_errors.append(float(np.max(np.abs(local_error(pert,t.x[k])-local_error(flip,t.x[k])))))
            old=t.x[k,13:].copy();powers=[]
            for _ in range(10):
                _,old,power=motor_interval(old,t.u[k,:nr],c.aux.taus[:nr],c.aux.J[:nr],c.aux.kq[:nr],c.aux.eta[:nr],.001)
                powers.append(power.sum())
            power_errors.append(float(np.max(np.abs(predicted_power(c,t.x[k,13:],t.u[k,:nr])-powers))))
        result=dict(vehicle=vehicle,**stats,jacobian_error=max(errors),sign_invariance_error=max(sign_errors),power_error_W=max(power_errors))
        result['passed']=bool(result['max_scaled_reference_defect']<1e-8 and result['jacobian_error']<1e-5 and result['sign_invariance_error']<1e-12 and result['power_error_W']<1e-7 and result['max_stationarity_residual']<1e-7)
        np.savez_compressed(out/f'{vehicle}_gains.npz',K=t.K,error_scale=t.scale,nominal_states=t.x,reference_driver=t.u)
        results.append(result);write(out/'verification.json',dict(passed=all(r['passed'] for r in results),complete=len(results)==3,results=results))
        print(json.dumps(result),flush=True)
    assert all(r['passed'] for r in results)


def run(args,out):
    gate=ROOT/'runs/feedback_tracking_preflight_v1'
    verification=read(gate/'verification.json');assert verification['passed'] and verification['complete']
    assert read(ROOT/'runs/offline_pitch_embedding_v1/audit.json')['passed']
    tracker=Tracker(args.vehicle,gate/f'{args.vehicle}_gains.npz');case=tracker.case
    if args.pulse:
        case.cfg['torque_pulse_Nm']=tracker.plan['diagnostics_if_nominal_pass']['body_torque_pulse_Nm']
        assert abs(case.cfg['prehover_s']+case.cfg['boost_s']+case.cfg['flip_s']-3.15)<1e-12
    summary,states=replay(case,tracker.u,out/'replay',dt=args.dt,controller=None if args.feedback_off else tracker)
    guard=preparation_guard(args.vehicle,states) if len(states)>250 else dict(passed=False)
    with (out/'feedback.jsonl').open('w',encoding='utf-8',newline='\n') as f:
        for row in tracker.rows:f.write(json.dumps(row)+'\n')
    result=dict(vehicle=args.vehicle,dt_s=args.dt,pulse=args.pulse,feedback_enabled=not args.feedback_off,
        task_passed=summary['passed'],preparation_guard=guard,
        max_correction_radps=max((r['max_actual_correction_radps'] for r in tracker.rows),default=0.),
        correction_limit_count=sum(r['correction_limited'] for r in tracker.rows),
        motor_box_count=sum(r['motor_box_limited'] for r in tracker.rows),
        predictive_scaling_count=sum(r['predictive_scale']<1-1e-9 for r in tracker.rows),
        reference_difference=trajectory_difference(states, np.load(tracker.folder/'control_states.npz')['states']) if len(states)==1538 else None,
        physical_power_governor_steps=summary['power_governor_steps'],physical_driver_clipped_steps=summary['driver_clipped_steps'])
    result['nominal_gate_passed']=bool(summary['passed'] and guard['passed'] and summary['power_governor_steps']==0 and summary['driver_clipped_steps']==0)
    if args.dt==.001 and not args.pulse:
        result['zero_error_reproduction_passed']=bool(result['reference_difference'] is not None and result['reference_difference']['position_m']<1e-5 and result['reference_difference']['body_rate_radps']<1e-6 and result['max_correction_radps']<1e-7)
    write(out/'result.json',result);print(json.dumps(result),flush=True)


def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['preflight','run']);p.add_argument('--vehicle',choices=list('ABC'));p.add_argument('--dt',type=float,choices=[.001,.0005],default=.001);p.add_argument('--pulse',action='store_true');p.add_argument('--feedback-off',action='store_true');p.add_argument('--out',type=Path,required=True);args=p.parse_args()
    out=args.out;out.mkdir(exist_ok=False,parents=True)
    manifest=dict(status='running',stage=args.stage,vehicle=args.vehicle,physics_dt_s=args.dt,pulse=args.pulse,feedback_enabled=not args.feedback_off,
        date='2026-11-13',physics_source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip())
    write(out/'manifest.json',manifest);snapshot(out)
    try:
        preflight(out) if args.stage=='preflight' else run(args,out)
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
