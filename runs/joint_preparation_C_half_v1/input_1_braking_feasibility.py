"""Fixed-prefix, single-shooting task-feasibility diagnostics, original plant validation."""
import os
for n in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[n]='1'
import argparse
import hashlib
import json
import subprocess
import sys
import time
import traceback
from pathlib import Path
import casadi as ca
import numpy as np
from offline_pitch_model import ROOT,REPO,read,write
from prespin_braking_model import Problem,reference
from prespin_braking_run import replay,evaluate_prediction,snapshot as original_snapshot
from offline_pitch_run import trajectory_difference
from smooth_prespin_model import signed_ledger
from core.dynamics import inertia_tensor_body_kgm2

PLAN=read(ROOT/'configs/braking_feasibility_plan.json')


class Diagnostic:
    def __init__(self,key,control_ms):
        self.key=key;self.dt=control_ms/1000;self.m=round(self.dt/.001);self.N=round(.22/self.dt)
        self.v=PLAN['vehicles'][key];self.source=ROOT/PLAN['sources'][key];self.p=Problem(self.v,.02)
        self.p.plan={'task':self.p.plan,'diagnostic':PLAN};self.c=self.p.c;self.nr=self.c.nr
        old=np.load(self.source/'replay/commands.npz')['driver_radps'][:,:self.nr]
        states=np.load(self.source/'replay/control_states.npz')['states'][:,:self.c.nx]
        self.entry=states[30].copy();self.prefix=np.repeat(old[:30],round(.01/self.dt),axis=0)
        brake=[];n=round(.02/self.dt)
        for k in range(n):
            a=3*k/n;b=3*(k+1)/n
            w=np.maximum(0,np.minimum(np.arange(3)+1,b)-np.maximum(np.arange(3),a))/(b-a)
            brake.append(w@old[30:33])
        self.warm=np.vstack([brake,np.repeat(old[33:],round(.01/self.dt),axis=0)])
        x=ca.MX.sym('x',self.c.nx);u=ca.MX.sym('u',self.nr);y=x;dense=[]
        for _ in range(self.m):y,_=self.c.f1(y,u);dense.append(y)
        full,half=signed_ledger(self.c)(x[13:],u)
        self.interval=ca.Function('feasibility_interval',[x,u],[y,ca.horzcat(*dense),full[:,:self.m],half[:,:2*self.m]])

    def build(self):
        N=self.N;n=self.nr;m=self.m
        us=ca.MX.sym('us',n,N);U=us*1000
        end,dense,raw,rawhalf=self.interval.mapaccum(N)(self.entry,U)
        e=ca.MX.sym('e',n,m*N);eh=ca.MX.sym('eh',n,2*m*N);rho=ca.MX.sym('rho')
        z=ca.vertcat(ca.vec(us),ca.vec(e),ca.vec(eh),rho)
        g=[];lo=[];hi=[]
        def constraint(expr,lower=-np.inf,upper=0.):
            g.append(ca.vec(expr));lo.extend([lower]*expr.numel());hi.extend([upper]*expr.numel())
        constraint(e-raw/100,0,np.inf);constraint(eh-rawhalf/100,0,np.inf)
        constraint(ca.sum1(e),-np.inf,2.995);constraint(ca.sum1(eh),-np.inf,2.995)
        constraint(ca.DM(self.c.aux.kt[:4]).T@(U[:4,:]**2)/20,-np.inf,(20-1e-6)/20)
        constraint(dense[2,:],7.51,np.inf)
        constraint((dense[0,:]**2+dense[1,:]**2)/.59**2,-np.inf,1.)
        constraint(ca.sum1(dense[3:6,:]**2)/1.99**2,-np.inf,1.)
        times=.3+np.arange(1,221)*.001;q,_,_,_=reference(times,.02,self.c.params.environment.gravity_mps2)
        normq=dense[6:10,:]/ca.repmat(ca.sqrt(ca.sum1(dense[6:10,:]**2)),4,1)
        angle=1-ca.sum1(normq*ca.DM(q.T))**2
        brake=np.flatnonzero(times<.32-1e-10).tolist();hold=np.flatnonzero(times>=.32-1e-10).tolist()
        tasks=ca.vertcat(ca.vec((-.016-dense[11,brake])/2),ca.vec((dense[11,brake]-2.04)/2),
            ca.vec((dense[10,brake]**2+dense[12,brake]**2)/.04**2-1),
            ca.vec(ca.sum1(dense[10:13,hold]**2)/.04**2-1),ca.vec(angle[:,hold]/np.sin(.016/2)**2-1))
        constraint(tasks-rho)
        _,_,r,rh=self.interval.mapaccum(N)(self.entry,self.warm.T)
        uflat=self.warm.T.reshape(-1,order='F')/1000
        ev=np.maximum(np.asarray(r)/100,0).reshape(-1,order='F');ehv=np.maximum(np.asarray(rh)/100,0).reshape(-1,order='F')
        ftask=ca.Function('task_warm',[us],[tasks]);r0=max(0.,float(np.max(np.asarray(ftask(self.warm.T/1000)))))+1
        x0=np.r_[uflat,ev+1e-8,ehv+1e-8,r0]
        lb=np.zeros(len(x0));ub=np.r_[np.tile(self.c.aux.wmax[:n]/1000,N),np.full(len(ev)+len(ehv)+1,np.inf)]
        outputs=ca.Function('trial',[z],[end,dense,raw,rawhalf,tasks])
        return {'x':z,'f':rho,'g':ca.vertcat(*g)},dict(x0=x0,lbx=lb,ubx=ub,lbg=np.array(lo),ubg=np.array(hi)),outputs


def snapshot(out,source=None):
    original_snapshot(out)
    files=[Path(__file__),ROOT/'src/smooth_prespin_model.py',ROOT/'configs/braking_feasibility_plan.json']
    amendment=ROOT/'configs/braking_feasibility_solver_amendment.json'
    if amendment.exists():files.append(amendment)
    sources={ROOT/p for p in PLAN['sources'].values()}
    if source:sources.add(source)
    for folder in sorted(sources):
        files += [folder/'replay/commands.npz',folder/'replay/control_states.npz',folder/'replay/physics.npz',folder/'result.json']
    hashes={}
    for i,p in enumerate(files):
        b=p.read_bytes();(out/f'input_{i}_{p.name}').write_bytes(b);hashes[p.relative_to(ROOT).as_posix()]=hashlib.sha256(b).hexdigest()
    write(out/'input_hashes.json',hashes);write(out/'diagnostic_plan.json',PLAN)


def preflight(out):
    rows=[]
    for key in PLAN['sources']:
        for ms in [10,5]:
            d=Diagnostic(key,ms);x=d.entry.copy();u=d.warm[0]
            y=x.copy();pw=[]
            for _ in range(d.m):y,p=d.c.f1(y,u);y=np.asarray(y).ravel();pw.append(float(p))
            end,dense,raw,half=d.interval(x,u)
            error=float(np.max(np.abs(y-np.asarray(end).ravel())));pe=float(np.max(np.abs(np.array(pw)-np.maximum(np.asarray(raw),0).sum(axis=0))))
            original=np.load(d.source/'replay/commands.npz')['driver_radps'][:,:d.nr]
            prefix_ok=np.array_equal(d.prefix,np.repeat(original[:30],round(.01/d.dt),axis=0))
            hold_ok=np.array_equal(d.warm[round(.02/d.dt):],np.repeat(original[33:],round(.01/d.dt),axis=0))
            rows.append(dict(key=key,control_ms=ms,state_error=error,power_error_W=pe,prefix_unchanged=prefix_ok,hold_unchanged=hold_ok,passed=error<1e-12 and pe<1e-8 and prefix_ok and hold_ok))
    d=Diagnostic('A',5);p=Problem('A',.03);p.plan={'task':p.plan,'diagnostic':PLAN}
    old=np.load(d.source/'replay/commands.npz')['driver_radps'];s,x=replay(p,np.repeat(old,2,axis=0),out/'A30_duplicate_5ms',control_dt=.005)
    prior=np.load(d.source/'replay/physics.npz')['states'];actual=np.load(out/'A30_duplicate_5ms/physics.npz')['states']
    equality=float(np.max(np.abs(prior-actual)))
    for ms in [10,5]:
        test=Diagnostic('A',ms);nlp,args,fn=test.build();value=fn(args['x0']);assert np.isfinite(np.asarray(value[0])).all()
    result=dict(passed=bool(all(r['passed'] for r in rows) and equality<1e-12 and s['passed']),interval_checks=rows,
        full_original_state_error=equality,duplicated_control_task_passed=s['passed'],new_original_replays=1)
    write(out/'verification.json',result);print(json.dumps(result),flush=True);assert result['passed']


def analytic(out):
    rows=[]
    for key in PLAN['sources']:
        d=Diagnostic(key,10);a=d.c.aux;I=inertia_tensor_body_kgm2(d.c.params)
        initial=np.r_[d.entry[13:],np.zeros(5-d.nr)]
        driver=np.where(a.matrix[4]<0,a.wmax,0.);ts=(np.arange(20)+.5)*.001
        omega=driver+(initial-driver)*np.exp(-ts[:,None]/a.taus)
        moment=(a.kt*omega**2)@a.matrix[4];impulse=-float(moment.sum()*.001)
        required=float(I[1,1]*max(d.entry[11]-.05,0))
        data=np.load(d.source/'replay/physics.npz');time=data['time_s'];x=data['states'];mask=(time>=.3-1e-10)&(time<=.33+1e-10)
        np.savez_compressed(out/f'{key}_aero_budget.npz',time_s=ts,driver_radps=driver,midpoint_radps=omega,pitch_aero_Nm=moment,
            archived_brake_time_s=time[mask],archived_brake_states=x[mask])
        rows.append(dict(key=key,vehicle=d.v,entry_pitch_rate_radps=float(d.entry[11]),Iyy_kgm2=float(I[1,1]),
            required_body_pitch_momentum_reduction_Nms=required,required_average_net_pitch_moment_Nm=required/.02,
            optimistic_aerodynamic_braking_impulse_Nms=impulse,aero_budget_over_required=impulse/required,
            aero_torque_at20ms_Nm=float((a.kt*(driver+(initial-driver)*np.exp(-.02/a.taus))**2)@a.matrix[4]),
            archived_rate_at20ms_radps=float(x[round(.32/.001),11]),archived_rate_at30ms_radps=float(x[round(.33/.001),11]),
            entry_tail_speed_radps=float(initial[4]),source=str(d.source.relative_to(ROOT))))
    write(out/'results.json',dict(cases=rows,new_original_replays=0,interpretation=PLAN['analytic_diagnostic']));print(json.dumps(rows),flush=True)


def solve(d,out,limited_memory=False):
    start=time.monotonic();nlp,args,trial=d.build()
    settings=PLAN['solver'];opts={'ipopt.'+k:v for k,v in settings.items() if k!='max_cpu_time_s'}
    opts.update({'ipopt.max_cpu_time':settings['max_cpu_time_s'],'ipopt.print_level':3,'ipopt.bound_relax_factor':0.,'ipopt.honor_original_bounds':'yes',
        'print_time':False,'error_on_fail':False})
    if limited_memory:opts['ipopt.hessian_approximation']='limited-memory'
    solver=ca.nlpsol('feasibility','ipopt',nlp,opts);solution=solver(**args);stats=solver.stats()
    clean=lambda x:x.tolist() if isinstance(x,np.ndarray) else (x.item() if isinstance(x,np.generic) else x)
    (out/'solver_stats.json').write_text(json.dumps(stats,default=clean,indent=2),encoding='utf-8')
    z=np.asarray(solution['x']).ravel();u=z[:d.nr*d.N].reshape((d.nr,d.N),order='F').T*1000;end,dense,raw,rawhalf,tasks=trial(z)
    predicted=np.vstack([d.entry,np.asarray(end).T]);commands=np.vstack([d.prefix,u])
    np.savez_compressed(out/'candidate.npz',decision=z,entry_state=d.entry,suffix_states=predicted,driver_radps=commands,suffix_time_s=.3+np.arange(d.N+1)*d.dt,
        normalized_task_violations=np.asarray(tasks).ravel())
    gv=np.asarray(solution['g']).ravel();viol=float(np.maximum.reduce([args['lbg']-gv,gv-args['ubg'],np.zeros_like(gv)]).max())
    bound=float(np.maximum.reduce([args['lbx']-z,z-args['ubx'],np.zeros_like(z)]).max())
    result=dict(key=d.key,vehicle=d.v,control_ms=round(d.dt*1000),return_status=stats['return_status'],solver_success=bool(stats['success']),
        iterations=int(stats['iter_count']),elapsed_s=time.monotonic()-start,rho=float(z[-1]),buffer_target=bool(z[-1]<=1e-6),
        max_constraint_violation=viol,max_bound_violation=bound,source=str(d.source.relative_to(ROOT)),
        hessian_approximation='limited-memory' if limited_memory else 'exact',
        actual_max_task_violation=max(0.,float(np.max(np.asarray(tasks)))))
    np.savez_compressed(out/'initial_guess.npz',decision=args['x0'],suffix_driver_radps=d.warm,entry_state=d.entry)
    write(out/'candidate.json',result)
    bounded=bool(np.isfinite(commands).all() and np.min(commands)>=-1e-9 and np.max(commands-d.c.aux.wmax[:d.nr])<=1e-8)
    if bounded:
        summary,x=replay(d.p,commands,out/'replay',control_dt=d.dt)
        diff,ok=evaluate_prediction(predicted,x[round(.3/d.dt):])
        result.update(summary=summary,prediction_comparison=diff,prediction_passed=ok,public_candidate=bool(summary['passed'] and ok))
    else:result.update(public_candidate=False,reason='Invalid/nonfinite final driver bounds: no input repair or physical replay')
    write(out/'result.json',result);print(json.dumps({k:result[k] for k in ['key','control_ms','return_status','rho','public_candidate','elapsed_s']}),flush=True)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['preflight','analytic','solve','half']);ap.add_argument('--key',choices=list(PLAN['sources']),default='A')
    ap.add_argument('--control-ms',type=int,choices=[10,5],default=10);ap.add_argument('--limited-memory',action='store_true');ap.add_argument('--source',type=Path);ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args();out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);d=Diagnostic(a.key,a.control_ms)
    manifest=dict(status='running',stage=a.stage,key=a.key,control_ms=a.control_ms,limited_memory=a.limited_memory,python=sys.version,numpy=np.__version__,casadi=ca.__version__,
        physics_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip())
    write(out/'manifest.json',manifest)
    try:
        snapshot(out,d.source)
        if a.stage=='preflight':preflight(out)
        elif a.stage=='analytic':analytic(out)
        else:
            assert read(ROOT/'runs/braking_feasibility_preflight_v1/verification.json')['passed']
            if a.stage=='solve':solve(d,out,a.limited_memory)
            else:
                source=a.source.resolve();u=np.load(source/'candidate.npz')['driver_radps'];summary,x=replay(d.p,u,out/'replay',dt=.0005,control_dt=d.dt)
                before=np.load(source/'replay/control_states.npz')['states'];diff=trajectory_difference(before,x) if len(before)==len(x) else None
                passed=bool(summary['passed'] and diff and diff['position_m']<=.04 and diff['attitude_deg']<=.4 and diff['body_rate_radps']<=.15)
                write(out/'result.json',dict(passed=passed,summary=summary,difference=diff,source=str(source.relative_to(ROOT)),candidate_sha256=hashlib.sha256((source/'candidate.npz').read_bytes()).hexdigest()))
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
