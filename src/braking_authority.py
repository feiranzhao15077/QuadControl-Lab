"""Frozen-body-rate actuator authority, not a rigid-body flight simulation."""
import os
for name in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[name]='1'
import hashlib
import json
import sys
import traceback
import zipfile
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from offline_pitch_model import ROOT,REPO,Case,read,write
from core.dynamics import inertia_tensor_body_kgm2
from experiments.tail_auxiliary.midpoint_response import MidpointHorizon,motor_interval


def accumulate(c,old,u,window,dt,rate):
    p=c.aux;w=old.copy();rows=[]
    for k in range(round(window/dt)):
        mid,new,power=motor_interval(w,u,p.taus,p.J,p.kq,p.eta,dt)
        wrench=p.matrix@(p.kt*mid**2)
        wrench[3:]-=(p.J*(new-w)/dt)@p.axes+np.cross(rate,(p.J*mid)@p.axes)
        rows.append(np.r_[k*dt,mid,wrench,power]);w=new
    return np.asarray(rows)


def solve(c,window,Bdriver=None):
    p=c.aux;rate=np.array([0.,2.,0.]);old=c.warm['states'][0,13:].copy()
    target=c.params.body.mass_kg*c.params.environment.gravity_mps2
    h=MidpointHorizon(p,old,rate,.001,window,20.)
    hh=MidpointHorizon(p,old,rate,.0005,window,20.)
    scales=np.array([target,.1,.1]);axes=[2,3,5];desired=np.array([target,0.,0.])
    def equality(x):return (h.evaluate(x)[0][axes]-desired)/scales
    def eqjac(x):return h.evaluate(x)[1][axes]/scales[:,None]
    def inequality(x):return np.r_[h.constraints(x)[0],hh.constraints(x)[0]]
    def injac(x):return np.vstack([h.constraints(x)[1],hh.constraints(x)[1]])
    def objective(x):
        wrench,jac,*_=h.evaluate(x)
        return float(wrench[4]),jac[4]
    upper=p.wmax/1000
    def valid(x):return bool(np.max(np.abs(equality(x)))<=1e-7 and np.min(inequality(x))>=-1e-9 and np.min(x)>=-1e-10 and np.max(x-upper)<=1e-10)
    hover=old/1000;seeds=[]
    if c.vehicle=='C':
        assert Bdriver is not None and valid(Bdriver)
        for fraction in [0.,.1,.3]:
            s=Bdriver.copy();s[4]=fraction*upper[4];seeds.append(s)
    else:
        for bias in [0.,.02,-.02]:
            s=hover.copy();s[:4]*=1+bias*np.array([1,1,-1,-1]);seeds.append(np.clip(s,0,upper))
    attempts=[];feasible=[]
    for i,seed in enumerate(seeds):
        if valid(seed):feasible.append((objective(seed)[0],seed.copy(),f'seed_{i}'))
        r=minimize(objective,seed,jac=True,method='SLSQP',bounds=list(zip(np.zeros(5),upper)),
            constraints=[dict(type='eq',fun=equality,jac=eqjac),dict(type='ineq',fun=inequality,jac=injac)],
            options=dict(maxiter=200,ftol=1e-10))
        ok=valid(r.x)
        attempts.append(dict(seed=i,initial_driver_scaled=seed.tolist(),success=bool(r.success),message=str(r.message),iterations=int(r.nit),feasible=ok,
            driver_scaled=r.x.tolist(),objective_Nm=float(r.fun),equality_max_scaled=float(np.abs(equality(r.x)).max()),inequality_min_scaled=float(inequality(r.x).min())))
        if ok:feasible.append((objective(r.x)[0],r.x.copy(),f'final_{i}'))
    assert feasible, 'No feasible actuator candidate, retain failure and stop'
    _,best,origin=min(feasible,key=lambda r:r[0]);dense=accumulate(c,old,best*1000,window,.001,rate);half=accumulate(c,old,best*1000,window,.0005,rate)
    w=dense[:,6:12].mean(axis=0);wh=half[:,6:12].mean(axis=0);I=inertia_tensor_body_kgm2(c.params)
    accel=np.linalg.solve(I,w[3:]-np.cross(rate,I@rate));accelh=np.linalg.solve(I,wh[3:]-np.cross(rate,I@rate))
    prediction_difference=float(np.max(np.abs(w-h.evaluate(best)[0])))
    refinement=dict(force_N=float(np.max(np.abs(w[:3]-wh[:3]))),torque_Nm=float(np.max(np.abs(w[3:]-wh[3:]))),pitch_relative=float(abs(accel[1]-accelh[1])/max(abs(accel[1]),1e-12)))
    power=float(dense[:,12:17].sum(axis=1).max());powerh=float(half[:,12:17].sum(axis=1).max())
    passed=bool(prediction_difference<1e-9 and refinement['force_N']<=.001 and refinement['torque_Nm']<=.0001 and refinement['pitch_relative']<=.001 and max(power,powerh)<=300+1e-8)
    result=dict(vehicle=c.vehicle,window_s=window,mass_kg=c.params.body.mass_kg,Iyy_kgm2=float(I[1,1]),initial_rotor_radps=old.tolist(),target_mean_Fz_N=target,
        selected_origin=origin,driver_scaled=best.tolist(),mean_wrench_N_Nm=w.tolist(),braking_acceleration_proxy_radps2=float(-accel[1]),
        peak_power_W=power,half_peak_power_W=powerh,model_energy_J=float(dense[:,12:17].sum()*.001),tail_peak_N=float((p.kt[4]*dense[:,5]**2).max()),
        peak_roll_residual_Nm=float(np.abs(dense[:,9]).max()),peak_yaw_residual_Nm=float(np.abs(dense[:,11]).max()),peak_Fz_deviation_N=float(np.abs(dense[:,8]-target).max()),
        prediction_difference=prediction_difference,refinement=refinement,numerically_checked=passed,attempts=attempts)
    return result,dense,half


def main():
    out=ROOT/'runs/braking_authority_v1';out.mkdir(exist_ok=False)
    plan=read(ROOT/'configs/braking_authority_plan.json');write(out/'plan.json',plan);manifest=dict(status='running',kind='local_actuator_calculation_not_flight')
    write(out/'manifest.json',manifest)
    paths={Path(__file__).resolve(),ROOT/'src/offline_pitch_model.py'}
    for module in list(sys.modules.values()):
        file=getattr(module,'__file__',None)
        if file:
            p=Path(file).resolve()
            if p.suffix=='.py' and p.is_relative_to(REPO):paths.add(p)
    with zipfile.ZipFile(out/'source_snapshot.zip','w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(paths):z.writestr(str(p.relative_to(ROOT)),p.read_bytes())
    inputs=[ROOT/'configs/offline_pitch_plan.json',ROOT/'runs/focused_pitch_middle_v1/protocol.json',ROOT/'runs/focused_pitch_middle_v1/quad_params.yaml']
    write(out/'hashes.json',{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in list(paths)+inputs})
    results=[]
    try:
        c=Case('C');old=c.warm['states'][0,13:];h=MidpointHorizon(c.aux,old,np.array([0.,2.,0.]),.001,.09,20.)
        x=old/1000;x=x.copy();x[:4]*=[1.03,.97,1.02,.98];x[4]=.25*c.aux.wmax[4]/1000
        axes=[2,3,5];jac=h.evaluate(x)[1][axes]
        fd=np.column_stack([(h.evaluate(x+np.eye(5)[i]*1e-6)[0][axes]-h.evaluate(x-np.eye(5)[i]*1e-6)[0][axes])/2e-6 for i in range(5)])
        err=float(np.max(np.abs(jac-fd)));write(out/'preflight.json',dict(mean_constraint_jacobian_error=err,passed=err<1e-5));assert err<1e-5
        for window in plan['windows_s']:
            Bdriver=None
            for v in 'ABC':
                c=Case(v);r,d,hf=solve(c,window,Bdriver)
                if v=='B':Bdriver=np.array(r['driver_scaled'])
                name=f'{v}_{round(window*1000)}ms';write(out/f'{name}.json',r)
                columns=np.array(['time_s']+[f'mid_rotor_{i}_radps' for i in range(5)]+['Fx_N','Fy_N','Fz_N','tx_Nm','ty_Nm','tz_Nm']+[f'model_power_{i}_W' for i in range(5)])
                np.savez_compressed(out/f'{name}.npz',samples=d,half_samples=hf,columns=columns)
                results.append(r);write(out/'results.json',results)
                print(json.dumps({k:r[k] for k in ['vehicle','window_s','braking_acceleration_proxy_radps2','tail_peak_N','numerically_checked']}),flush=True)
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
