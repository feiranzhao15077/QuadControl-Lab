"""Bounded smooth reformulation checks/solves; original plant is the validator."""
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
import numpy as np
import casadi as ca
from offline_pitch_model import ROOT,REPO,read,write
from prespin_braking_model import Problem
from prespin_braking_run import snapshot as original_snapshot,replay,evaluate_prediction
from offline_pitch_run import trajectory_difference
from smooth_prespin_model import signed_ledger,compress_brake

PLAN=read(ROOT/'configs/smooth_prespin_plan.json')


def snapshot(out,source=None):
    original_snapshot(out)
    files=[Path(__file__),ROOT/'src/smooth_prespin_model.py',ROOT/'configs/smooth_prespin_plan.json']
    repair=ROOT/'configs/smooth_prespin_repair_plan.json'
    if repair.exists():files.append(repair)
    if source:
        files += [source/'replay/commands.npz',source/'replay/control_states.npz',source/'result.json']
    hashes={}
    for i,p in enumerate(files):
        data=p.read_bytes();(out/f'input_{i}_{p.name}').write_bytes(data)
        hashes[p.relative_to(ROOT).as_posix()]=hashlib.sha256(data).hexdigest()
    write(out/'new_source_and_input_hashes.json',hashes);write(out/'smooth_plan.json',PLAN)


def problem(v,ms):
    p=Problem(v,ms/1000);p.plan={'inherited_task':p.plan,'optimization_study':PLAN}
    return p


def warm(p,source):
    u=np.load(source/'replay/commands.npz')['driver_radps'][:,:p.nr]
    x=np.load(source/'replay/control_states.npz')['states'][:,:p.nx]
    if p.T==.02:
        u=compress_brake(u);rows=[p.initial]
        for command in u:rows.append(np.asarray(p.interval(rows[-1],command)[0]).ravel())
        x=np.asarray(rows)
    assert x.shape==(p.N+1,p.nx) and u.shape==(p.N,p.nr)
    assert np.max(np.abs(x[0]-p.initial))<1e-10
    return x,u


def preflight(out):
    rows=[]
    for v in 'ABC':
        p=problem(v,30);x,u=warm(p,ROOT/PLAN['warm_30ms'][v]);f=signed_ledger(p.c)
        r,rh=f.map(p.N,'serial')(x[:-1,13:].T,u.T)
        _,_,old,oldhalf=p.interval.map(p.N,'serial')(x[:-1].T,u.T)
        r=np.asarray(r);rh=np.asarray(rh)
        err1=float(np.max(np.abs(np.maximum(r,0).sum(axis=0)-np.asarray(old).reshape(-1,order='F'))))
        errhalf=float(np.max(np.abs(np.maximum(rh,0).sum(axis=0)-np.asarray(oldhalf).reshape(-1,order='F'))))
        z=ca.MX.sym('z',2*p.nr);a,b=f(z[:p.nr]*1000,z[p.nr:]*1000)
        yy=ca.vertcat(ca.vec(a),ca.vec(b))/100
        jac=ca.jacobian(yy,z);hess,grad=ca.hessian(ca.sum1(yy),z)
        fun=ca.Function('ledger_derivatives',[z],[yy,jac,grad,hess])
        zz=np.r_[x[30,13:],u[30]]/1000;eps=1e-5;val,J,G,H=fun(zz)
        basis=np.eye(len(zz))*eps
        fd=np.column_stack([(np.asarray(fun(zz+d)[0]).ravel()-np.asarray(fun(zz-d)[0]).ravel())/(2*eps) for d in basis])
        hfd=np.column_stack([(np.asarray(fun(zz+d)[2]).ravel()-np.asarray(fun(zz-d)[2]).ravel())/(2*eps) for d in basis])
        je=float(np.max(np.abs(np.asarray(J)-fd)));he=float(np.max(np.abs(np.asarray(H)-hfd)))
        oldop,*_=p.build(0,warm_start=(x,u));newop,*_=p.build(0,warm_start=(x,u),power_epigraph=True)
        go=np.asarray(oldop.debug.value(oldop.g,oldop.initial())).ravel()
        gn=np.asarray(newop.debug.value(newop.g,newop.initial())).ravel()
        prefix=p.nx*(p.N+1)+p.nr*(2*p.N+1)
        same=float(max(np.max(np.abs(go[:prefix]-gn[:prefix])),np.max(np.abs(go[prefix+30*p.N:]-gn[prefix+(60*p.nr+30)*p.N:]))))
        cu=compress_brake(u)
        compress_ok=np.array_equal(cu[:30],u[:30]) and np.array_equal(cu[32:],u[33:]) and len(cu)==52
        rows.append(dict(vehicle=v,power_error_W=err1,half_power_error_W=errhalf,jacobian_error=je,hessian_error=he,
            unchanged_nonpower_constraint_error=same,compression_preserves_preparation_and_hold=bool(compress_ok),
            original_variables=int(oldop.nx),epigraph_variables=int(newop.nx),epigraph_constraints=int(newop.ng),
            signed_ledger_nonpositive_samples=int(np.sum(r<=0)),
            passed=bool(err1<1e-8 and errhalf<1e-8 and je<1e-5 and he<1e-3 and same<1e-12 and compress_ok)))
    b=problem('B',30);c=problem('C',30);x,u=warm(b,ROOT/PLAN['warm_30ms']['B'])
    rb=signed_ledger(b.c).map(b.N)(x[:-1,13:].T,u.T)
    rc=signed_ledger(c.c).map(c.N)(np.c_[x[:-1,13:],np.zeros(b.N)].T,np.c_[u,np.zeros(b.N)].T)
    embedding=float(max(np.max(np.abs(np.asarray(rb[i])-np.asarray(rc[i])[:4])) for i in [0,1]))
    tail=float(max(np.max(np.abs(np.asarray(rc[i])[4])) for i in [0,1]))
    result=dict(passed=all(r['passed'] for r in rows) and embedding<1e-12 and tail==0.,checks=rows,zero_tail_ledger_error_W=embedding,tail_ledger_W=tail,
        new_original_plant_flights=0,semantics='Equivalent power expression and unchanged other constraints on archived physical data; not an experiment with new flight inputs')
    write(out/'verification.json',result);print(json.dumps(result),flush=True)
    assert result['passed'],'smooth preflight failed'


def repair_preflight(out):
    p=problem('C',30);x,u=warm(p,ROOT/PLAN['warm_30ms']['C'])
    old,*_=p.build(0,warm_start=(x,u),power_epigraph=True)
    new,*_=p.build(0,warm_start=(x,u),power_epigraph=True,omit_initial_motor_bounds=True)
    go=np.asarray(old.debug.value(old.g,old.initial())).ravel();gn=np.asarray(new.debug.value(new.g,new.initial())).ravel()
    start=p.nx*(p.N+1)+p.nr*p.N;keep=np.ones(len(go),dtype=bool);keep[start:start+p.nr]=False
    error=float(np.max(np.abs(go[keep]-gn)))
    eq=p.nx*p.N+17;bound=start+4
    j=ca.jacobian(old.g[eq]-old.g[bound],old.x)
    duplicate=float(np.max(np.abs(np.asarray(ca.Function('duplicate',[old.x],[j])(old.debug.value(old.x,old.initial()))))))
    result=dict(passed=error==0. and duplicate==0.,remaining_constraint_value_error=error,
        duplicate_initial_tail_constraint_gradient_error=duplicate,removed_constraints=p.nr,
        fixed_initial_motor_radps=p.initial[13:].tolist(),
        justification='Removed inequalities are implied by unchanged initial-state equalities and verified in-range initial values; no physical relaxation.')
    write(out/'verification.json',result);assert result['passed'];print(json.dumps(result),flush=True)


def solve(p,source,form,out,strict=False):
    x,u=warm(p,source);np.savez_compressed(out/'initial_guess.npz',states=x,driver_radps=u)
    start=time.monotonic();o,X,U,obj,defect=p.build(0,warm_start=(x,u),power_epigraph=form=='epigraph',omit_initial_motor_bounds=strict)
    opts={k:PLAN['solver'][k] for k in ['max_iter','tol','constr_viol_tol','hessian_approximation','mu_strategy','acceptable_iter']}
    opts.update(max_cpu_time=PLAN['solver']['max_cpu_time_s'],print_level=3,bound_relax_factor=0.,honor_original_bounds='yes')
    if strict:opts.update(dual_inf_tol=1e-8,compl_inf_tol=1e-8)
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
    clean=lambda value:value.tolist() if isinstance(value,np.ndarray) else (value.item() if isinstance(value,np.generic) else value)
    (out/'solver_stats.json').write_text(json.dumps(stats,default=clean,indent=2),encoding='utf-8')
    np.savez_compressed(out/'candidate.npz',time_s=np.arange(p.N+1)*.01,states=xs,driver_radps=us)
    g=np.asarray(sol.value(o.g)).ravel();lo=np.asarray(sol.value(o.lbg)).ravel();hi=np.asarray(sol.value(o.ubg)).ravel()
    violation=float(np.max(np.maximum.reduce([lo-g,g-hi,np.zeros_like(g)])))
    lam=np.asarray(sol.value(o.lam_g)).ravel()
    stationarity=float(np.max(np.abs(sol.value(ca.gradient(o.f+ca.dot(o.lam_g,o.g),o.x)))))
    comp=[]
    for gi,li,hi_,mult in zip(g,lo,hi,lam):
        if li==hi_:continue
        if mult>0 and np.isfinite(hi_):comp.append(abs(mult*(hi_-gi)))
        elif mult<0 and np.isfinite(li):comp.append(abs(mult*(gi-li)))
    complementarity=float(max(comp,default=0.))
    np.savez_compressed(out/'multipliers.npz',lambda_g=lam)
    raw,_=signed_ledger(p.c).map(p.N)(xs[:-1,13:].T,us.T)
    true_energy=float(.001*np.maximum(np.asarray(raw),0).sum());gap=0.
    if form=='epigraph':
        e=np.asarray(sol.value(p.build_metadata['e']));eh=np.asarray(sol.value(p.build_metadata['eh']))
        gap=float(.1*e.sum()-true_energy)
        np.savez_compressed(out/'epigraph.npz',power_1ms_W=100*e,power_half_W=100*eh,signed_1ms_W=np.asarray(raw))
    result=dict(vehicle=p.v,window_ms=round(p.T*1000),formulation=form,source=str(source.relative_to(ROOT)),
        solver_success=success,return_status=stats['return_status'],iterations=int(stats.get('iter_count',-1)),elapsed_s=time.monotonic()-start,
        objective=float(sol.value(obj)),signed_positive_part_energy_J=true_energy,epigraph_gap_J=gap,
        max_constraint_violation=violation,max_scaled_defect=float(np.max(np.abs(sol.value(defect)))),
        strict_repair=strict,unscaled_stationarity=stationarity,unscaled_complementarity=complementarity,
        max_abs_multiplier=float(np.max(np.abs(lam))),strict_optimality_pass=bool(stationarity<=1e-8 and complementarity<=1e-8 and violation<=1e-9))
    write(out/'candidate.json',result)
    summary,actual=replay(p,us,out/'replay');diff,pred_ok=evaluate_prediction(xs,actual)
    result.update(summary=summary,prediction_comparison=diff,prediction_passed=pred_ok,
        validated_candidate=bool(summary['passed'] and pred_ok and abs(gap)<=.001),
        formal_convergence=bool(success and stats['return_status']=='Solve_Succeeded' and (not strict or result['strict_optimality_pass'])),
        energy_prediction_error_J=abs(true_energy-summary['model_electric_energy_J']))
    write(out/'result.json',result)
    print(json.dumps({k:result[k] for k in ['vehicle','window_ms','formulation','return_status','validated_candidate','formal_convergence','epigraph_gap_J','elapsed_s']}),flush=True)


def half(p,source,out):
    u=np.load(source/'replay/commands.npz')['driver_radps'];summary,x=replay(p,u,out/'replay',dt=.0005)
    old=np.load(source/'replay/control_states.npz')['states'];diff=trajectory_difference(old,x) if len(old)==len(x) else None
    ok=bool(diff and diff['position_m']<=.04 and diff['attitude_deg']<=.4 and diff['body_rate_radps']<=.15)
    write(out/'result.json',dict(passed=bool(summary['passed'] and ok),difference=diff,summary=summary,source=str(source.relative_to(ROOT))))


def main():
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['preflight','repair_preflight','solve','half']);ap.add_argument('--vehicle',choices=list('ABC'))
    ap.add_argument('--window',type=int,choices=[30,20],default=30);ap.add_argument('--formulation',choices=['old','epigraph'],default='epigraph')
    ap.add_argument('--source',type=Path);ap.add_argument('--strict',action='store_true');ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    a.source=a.source.resolve() if a.source else None
    manifest=dict(status='running',stage=a.stage,vehicle=a.vehicle,window_ms=a.window,formulation=a.formulation,strict_repair=a.strict,
        python=sys.version,casadi=ca.__version__,numpy=np.__version__,physics_source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip())
    write(out/'manifest.json',manifest)
    try:
        snapshot(out,a.source)
        if a.stage=='preflight':preflight(out)
        elif a.stage=='repair_preflight':repair_preflight(out)
        else:
            assert read(ROOT/'runs/smooth_prespin_preflight_v1/verification.json')['passed']
            p=problem(a.vehicle,a.window)
            if a.strict:
                assert read(ROOT/'runs/smooth_prespin_repair_preflight_v1/verification.json')['passed']
                p.plan['numerical_repair']=read(ROOT/'configs/smooth_prespin_repair_plan.json')
            if a.stage=='solve':solve(p,a.source,a.formulation,out,a.strict)
            else:half(p,a.source,out)
        manifest['status']='completed'
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
