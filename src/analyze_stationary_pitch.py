"""Read saved prescribed-pitch flights, independently check gates and physics."""
import csv
import hashlib
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from stationary_pitch import ROOT,read,write,load_plan,archive,pitch_reference,residual_tail_x
from single_axis_model import VectorPlant
from servo_response import forecast_tail


def trace(path):
    plan=read(path/'case_plan.json'); s=read(path/'summary.json')
    samples=np.load(path/'trajectory.npz')['samples']; t,x=samples[:,0],samples[:,1:]
    rot=Rotation.from_quat(x[:,[7,8,9,6]])
    ref=np.array([pitch_reference(time,plan) for time in t])
    target=Rotation.from_euler('y',ref[:,None])
    error=np.rad2deg((target.inv()*rot).magnitude())
    pos=np.linalg.norm(x[:,:3]-[0,0,plan['task']['altitude_m']],axis=1)
    s['path']=path.relative_to(ROOT).as_posix()
    return s,(t,x,np.rad2deg(rot.as_euler('xyz')[:,1]),np.rad2deg(ref),error,pos)


def audit(path):
    plan=read(path/'case_plan.json'); s,data=trace(path)
    t,x,pitch,ref,error,pos=data; dt=s['physics_dt_s']
    p=VectorPlant(plan,s['group'],s['slow'])
    rec=np.load(path/'actuators.npz')['samples']; controls=read(path/'controls.json')
    n=len(rec)
    expected=rec[:,6:11]+(x[:-1,13:18]-rec[:,6:11])*np.exp(-dt/p.taus)
    motor_error=float(np.max(np.abs(expected-x[1:,13:18])))
    physics_error,prediction_error=0.,0.
    for i in sorted(set(min(round(time/dt),n-1) for time in [2.5,5.5,10.5])):
        end,_=p.raw_step(x[i],rec[i,6:11],rec[i,11],dt)
        physics_error=max(physics_error,float(np.max(np.abs(end-x[i+1]))))
    for ci in sorted(set(min(round(time/.01),len(controls)-1) for time in [2.5,5.5,10.5])):
        row=controls[ci]
        if 'predicted_mid_state' not in row: continue
        i=round(row['time_s']/dt)
        mid,end,_=forecast_tail(p,x[i],np.array(row['predictor_driver_request']),row['desired_angle_rad'],row['response_horizon_s'])
        prediction_error=max(prediction_error,float(np.max(np.abs(mid-row['predicted_mid_state']))),
                             float(np.max(np.abs(end-row['predicted_end_state']))))
    command_error,pose_error,identity_error=0.,0.,0.
    for row in controls:
        if row['mode']!='prescribed_pitch': continue
        i=round(row['time_s']/dt); R=Rotation.from_quat(x[i,[7,8,9,6]]).as_matrix()
        cfg=plan['controller']; desired=np.array([0,0,plan['task']['altitude_m']])
        acc=np.clip(cfg['position_gain']*(desired-x[i,:3])-cfg['velocity_gain']*x[i,3:6],
                    -cfg['acceleration_limit_mps2'],cfg['acceleration_limit_mps2'])
        F=p.mass*(acc+np.array([0,0,p.g])); f=residual_tail_x(R,F)
        command_error=max(command_error,abs(f-row['requested_tail_x_N']))
        z=(F[2]-R[2,0]*f)/R[2,2]; rebuilt=R@np.array([f,0,z])
        identity_error=max(identity_error,float(np.max(np.abs(rebuilt[[0,2]]-F[[0,2]]))))
        desired_R=np.array(row['desired_rotation'])
        pose_error=max(pose_error,abs(np.arctan2(desired_R[0,2],desired_R[0,0])-pitch_reference(row['time_s'],plan)))
    mask=(t>=2-1e-10)&(t<=9+1e-10); energy=np.diff(x[:,20])
    checks=dict(clock=len(x)==n+1 and np.max(np.abs(np.diff(t)-dt))<1e-12 and np.max(np.abs(rec[:,0]-t[:-1]))<1e-12,
        finite=np.isfinite(x).all() and np.isfinite(rec).all(),
        quaternion=np.max(np.abs(np.linalg.norm(x[:,6:10],axis=1)-1))<1e-12,
        motors=motor_error<1e-9,physical_replay=physics_error<1e-9,predictor_replay=prediction_error<1e-9,
        pitch_command=pose_error<1e-10,tail_command=command_error<1e-10,xz_identity=identity_error<1e-10,
        motor_bounds=np.all(x[:,13:18]>=-1e-9) and np.all(x[:,13:18]<=p.wmax+1e-9),
        main_bound=np.max(np.sum(p.kt[:4]*x[:,13:17]**2,axis=1))<=20+1e-8,
        hinge_bounds=np.max(np.abs(x[:,18]))<=np.deg2rad(p.servo['angle_limit_deg'])+1e-8 and
                     np.max(np.abs(x[:,19]))<=np.deg2rad(p.servo['no_load_degps'])+1e-8,
        power=rec[:,12].max()<=300+1e-6,
        energy=np.all(energy>=-1e-9) and np.all(energy<=rec[:,12]*dt+1e-8),
        energy_summary=abs(x[-1,20]-s['electrical_energy_J'])<1e-8,
        servo_ledger=abs(rec[:,17].sum()-s['servo_energy_J'])<1e-8,
        position_summary=abs(float(pos.max())-s['max_position_error_m'])<1e-12,
        attitude_summary=abs(float(error[mask].max())-s['max_attitude_tracking_error_deg'])<1e-10)
    checks={k:bool(v) for k,v in checks.items()}
    return dict(passed=all(checks.values()),checks=checks,motor_error=motor_error,
        physical_replay_error=physics_error,prediction_replay_error=prediction_error,
        max_tail_command_error_N=command_error,max_xz_identity_error_N=identity_error,max_pitch_command_error_rad=pose_error)


def main():
    plan=load_plan(); base=ROOT/'runs/stationary_pitch_v2'
    assert read(base/'manifest.json')['status']=='completed'
    out=ROOT/'runs/stationary_pitch_analysis_v1'; out.mkdir(exist_ok=False); archive(out,plan)
    names=[s['name'] for s in plan['pitch_study']['cases']]
    first,selected,traces,diagnosis={},{},{},{}
    for name in names:
        first[name],traces[name]=trace(base/(name+'_1ms'))
        half=base/(name+'_0p5ms')
        selected[name]=trace(half)[0] if half.exists() else first[name]
        t,x,_,_,_,pos=traces[name]
        controls=read(base/(name+'_1ms')/'controls.json')
        active=[r for r in controls if r['mode']=='prescribed_pitch']
        saturated=[r for r in active if r['tail_direction_saturated']]
        excess=np.flatnonzero(pos>plan['acceptance']['max_position_error_m'])
        diagnosis[name]=dict(first_path_exceedance_s=float(t[excess[0]]) if len(excess) else None,
            first_direction_saturation_s=saturated[0]['time_s'] if saturated else None,
            direction_saturated_duration_s=len(saturated)*plan['task']['control_dt_s'],
            max_requested_body_x_N=max(abs(r['requested_tail_x_N']) for r in active),
            minimum_requested_body_x_N=min(r['requested_tail_x_N'] for r in active),
            maximum_requested_body_x_N=max(r['requested_tail_x_N'] for r in active))
    paths=[base/s['case'] for s in read(base/'summaries.json')]
    audits={p.name:audit(p) for p in paths}; refinements=read(base/'refinement.json')
    result=dict(first=first,selected=selected,audits=audits,refinement=refinements,diagnosis_1ms=diagnosis,
        unique_physical_flights=len(paths),reuse='A raw1ms reused after SciPy metrics reshape; no repeated physical flight',
        qualification='Compare combined position/prescribed-attitude task. Energy of failed baselines is not a same-task efficiency comparison.')
    write(out/'results.json',result)
    columns=['case','task_passed','position_task_passed','physics_dt_s','max_position_error_m',
        'max_attitude_tracking_error_deg','max_altitude_error_m','final_position_error_m','final_speed_mps',
        'electrical_energy_J','peak_power_W','alpha_min_deg','alpha_max_deg','peak_alpha_rate_degps',
        'tail_direction_saturated_control_cycles']
    with (out/'comparison.csv').open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore'); writer.writeheader()
        for name,val in selected.items(): writer.writerow(dict(val,case=name))
    inputs={p/f for p in paths for f in ['trajectory.npz','actuators.npz','controls.json','summary.json','case_plan.json']}
    inputs|={base/f for f in ['manifest.json','plan.json','preflight.json','static_screen.json','refinement.json','preflight_reuse.json']}
    write(out/'data_hashes.json',{p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(inputs)})
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
    fig,axes=plt.subplots(3,2,figsize=(12,10),layout='constrained')
    colors=['#0072B2','#777777','#CC79A7','#009E73','#E69F00','#D55E00']; styles=['-','--',':','-','--',':']
    kt=VectorPlant(plan,'C').kt[4]
    for i,name in enumerate(names):
        t,x,pitch,ref,error,pos=traces[name]; label=name+(' [FAIL]' if not first[name]['task_passed'] else '')
        values=[pitch,error,pos,pos*100,kt*x[:,17]**2*np.sin(x[:,18]),x[:,20]]
        for j,(ax,val) in enumerate(zip(axes.flat,values)):
            if j==3 and not name.startswith('C'): continue
            if j==1:
                mask=(t>=2)&(t<=9); ax.plot(t[mask],val[mask],color=colors[i],ls=styles[i],lw=1.4,label=label)
            else: ax.plot(t,val,color=colors[i],ls=styles[i],lw=1.4,label=label)
    axes[0,0].plot(t,ref,'k:',lw=1,label='Pitch reference')
    axes[0,1].axhline(2,color='black',ls=':',lw=1)
    axes[1,0].axhline(.2,color='black',ls=':',lw=1)
    titles=['Actual pitch and requested motion','Full attitude tracking error (2 deg gate)',
            'Position hold: all cases (0.20 m gate)','Position hold: active tail detail',
            'Actual tail body-x force','Electrical energy (failed tasks labelled)']
    units=['Pitch (deg)','Error (deg)','Error (m)','Error (cm)','Force (N)','Energy (J)']
    for ax,title,unit in zip(axes.flat,titles,units):
        ax.set(title=title,ylabel=unit,xlabel='Python simulation time (s)',xlim=(0,12))
        ax.axvspan(2,9,color='#0072B2',alpha=.04); ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8,ncol=2); axes[1,1].legend(fontsize=8)
    fig.suptitle('Stationary +/-10 deg pitch: saved physical1ms trajectories\nSame position/attitude gates; simulations only; no gain tuning',fontsize=13)
    fig.savefig(ROOT/'figures/stationary_pitch.png',dpi=160)
    fig.savefig(ROOT/'figures/stationary_pitch.pdf'); plt.close(fig)
    passed=all(a['passed'] for a in audits.values())
    write(out/'manifest.json',dict(status='completed' if passed else 'failed',
        semantics='Saved-data analysis with sampled physical/predictor steps only; no new full flights',
        figure_hashes={f:hashlib.sha256((ROOT/'figures'/f).read_bytes()).hexdigest() for f in ['stationary_pitch.png','stationary_pitch.pdf']}))
    print(json.dumps(dict(audits_passed=passed,selected={k:{f:v[f] for f in columns if f in v} for k,v in selected.items()},refinement=refinements),indent=2))
    assert passed


if __name__=='__main__': main()
