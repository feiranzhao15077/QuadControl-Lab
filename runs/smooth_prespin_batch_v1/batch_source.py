"""Declared finite pipeline; existing completed A diagnostic is never rerun."""
import os
for n in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[n]='1'
import hashlib
import subprocess
import sys
import traceback
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT,read,write
from run_smooth_prespin import PLAN,problem


def run(stage,name,v='A',ms=30,form='epigraph',source=None):
    out=ROOT/'runs'/name
    if out.exists():
        assert read(out/'manifest.json')['status']=='completed',f'Unfinished prior run: {out}'
        return out
    args=[sys.executable,str(ROOT/'src/run_smooth_prespin.py'),stage,'--vehicle',v,'--window',str(ms),'--formulation',form,'--out',str(out)]
    if source:args+=['--source',str(source)]
    print('START '+name,flush=True)
    with (ROOT/'runs'/f'{name}.console.log').open('w',encoding='utf-8') as f:subprocess.run(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
    print('DONE '+name,flush=True);return out


def embedding(source,out):
    b=problem('B',30);c=problem('C',30)
    x=np.load(source/'replay/control_states.npz')['states'];u=np.load(source/'replay/commands.npz')['driver_radps']
    rb=b.interval.map(b.N)(x[:-1,:17].T,u[:,:4].T);rc=c.interval.map(c.N)(x[:-1,:18].T,u.T)
    e=float(np.max(np.abs(np.asarray(rb[0])-np.asarray(rc[0])[:17])))
    p=float(max(np.max(np.abs(np.asarray(rb[k])-np.asarray(rc[k]))) for k in [2,3]))
    result=dict(passed=e<1e-12 and p<1e-12,state_error=e,power_error_W=p,reference=str(source.relative_to(ROOT)),
        command_sha256=hashlib.sha256((source/'replay/commands.npz').read_bytes()).hexdigest(),
        note='B original1ms and half-step flights are retained as C zero-tail feasible references, supported by identical dynamics; no duplicated C flight or new optimum is claimed.')
    write(out/'C_zero_tail_reference.json',result);assert result['passed']


def main():
    out=ROOT/'runs/smooth_prespin_batch_v1';out.mkdir(exist_ok=False)
    (out/'batch_source.py').write_bytes(Path(__file__).read_bytes());write(out/'plan.json',PLAN)
    index=dict(status='running',solves=[],half=[],gates={})
    def record(folder):
        r=read(folder/'result.json')
        index['solves'].append(dict(path=str(folder.relative_to(ROOT)),vehicle=r['vehicle'],window_ms=r['window_ms'],formulation=r['formulation'],
            status=r['return_status'],formal=r['formal_convergence'],valid=r['validated_candidate']))
        write(out/'progress.json',index);return r
    def check_half(v,ms,folder,result):
        if not result['validated_candidate']:return False
        half=run('half',f'smooth_prespin_{v}{ms}_half_v1',v,ms,source=folder)
        passed=read(half/'result.json')['passed']
        index['half'].append(dict(path=str(half.relative_to(ROOT)),vehicle=v,window_ms=ms,passed=passed))
        write(out/'progress.json',index);return passed
    try:
        old=run('solve','smooth_prespin_A30_old_v2',form='old',source=ROOT/PLAN['warm_30ms']['A']);record(old)
        a=run('solve','smooth_prespin_A30_new_v1',source=ROOT/PLAN['warm_30ms']['A']);r=record(a)
        ok=check_half('A',30,a,r) and r['formal_convergence'];index['gates']['A30']=ok
        if not ok:
            index.update(status='stopped_at_gate',reason='New A30 formal convergence/physical/half-step gate failed');write(out/'result.json',index);return
        sources={'A':a};all_ok=True
        for v in 'BC':
            folder=run('solve',f'smooth_prespin_{v}30_new_v1',v,30,source=ROOT/PLAN['warm_30ms'][v]);r=record(folder)
            good=check_half(v,30,folder,r) and r['formal_convergence'];index['gates'][v+'30']=good
            all_ok=all_ok and good;sources[v]=folder
        if index['gates']['B30']:embedding(sources['B'],out)
        if not all_ok:
            index.update(status='stopped_at_gate',reason='At least one new B/C30 case did not meet the formal/physical/half-step gate;20ms not attempted')
            write(out/'result.json',index);return
        for v in 'ABC':
            folder=run('solve',f'smooth_prespin_{v}20_new_v1',v,20,source=sources[v]);r=record(folder)
            good=check_half(v,20,folder,r);index['gates'][v+'20']=bool(good and r['formal_convergence'])
        index['status']='completed';write(out/'result.json',index)
    except Exception:
        index['status']='execution_failed';write(out/'result.json',index)
        (out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise


if __name__=='__main__':main()
