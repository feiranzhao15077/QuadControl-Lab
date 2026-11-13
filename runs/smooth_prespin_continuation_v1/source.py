"""One declared C repair then the originally conditional20ms trials, at most8 solves total."""
import os
for n in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[n]='1'
import re
import subprocess
import sys
import traceback
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT,read,write
from run_smooth_prespin import problem


def run(stage,name,v,ms,source):
    out=ROOT/'runs'/name;assert not out.exists()
    args=[sys.executable,str(ROOT/'src/run_smooth_prespin.py'),stage,'--vehicle',v,'--window',str(ms),'--strict','--source',str(source),'--out',str(out)]
    print('START '+name,flush=True)
    with (ROOT/'runs'/f'{name}.console.log').open('w',encoding='utf-8') as f:subprocess.run(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
    print('DONE '+name,flush=True);return out


def main():
    out=ROOT/'runs/smooth_prespin_continuation_v1';out.mkdir(exist_ok=False)
    (out/'source.py').write_bytes(Path(__file__).read_bytes());write(out/'amendment.json',read(ROOT/'configs/smooth_prespin_repair_plan.json'))
    audit={}
    for v in 'AB':
        console=(ROOT/f'runs/smooth_prespin_{v}30_new_v1.console.log').read_text(encoding='utf-8-sig')
        get=lambda label:float(re.search('^'+label+r'.*$',console,re.M).group().split()[-1])
        audit[v]=dict(unscaled_dual=get('Dual infeasibility'),unscaled_complementarity=get('Complementarity'),unscaled_constraint=get('Constraint violation'))
        assert audit[v]['unscaled_dual']<=1e-8 and audit[v]['unscaled_complementarity']<=1e-8 and audit[v]['unscaled_constraint']<=1e-9
    write(out/'prior_unscaled_audit.json',audit)
    sources={v:ROOT/f'runs/smooth_prespin_{v}30_new_v1' for v in 'AB'};sources['C']=ROOT/'runs/smooth_prespin_C30_new_v2'
    index=dict(status='running',repair=str(sources['C'].relative_to(ROOT)),solves=[],half=[],gates={})
    try:
        r=read(sources['C']/'result.json');ok=r['validated_candidate'] and r['formal_convergence'] and r['strict_optimality_pass']
        if ok:
            h=run('half','smooth_prespin_C30_half_v2','C',30,sources['C']);ok=read(h/'result.json')['passed']
            index['half'].append(dict(vehicle='C',window_ms=30,path=str(h.relative_to(ROOT)),passed=ok))
        index['gates']['repaired_C30']=bool(ok)
        if not ok:
            index.update(status='stopped_at_gate',reason='One declared C repair still failed; no20ms continuation');write(out/'result.json',index);return
        for v in 'ABC':
            p=run('solve',f'smooth_prespin_{v}20_new_v1',v,20,sources[v]);r=read(p/'result.json')
            index['solves'].append(dict(vehicle=v,window_ms=20,path=str(p.relative_to(ROOT)),formal=r['formal_convergence'],valid=r['validated_candidate']))
            ok=False
            if r['validated_candidate']:
                h=run('half',f'smooth_prespin_{v}20_half_v1',v,20,p);ok=read(h/'result.json')['passed']
                index['half'].append(dict(vehicle=v,window_ms=20,path=str(h.relative_to(ROOT)),passed=ok))
            index['gates'][v+'20']=bool(ok and r['formal_convergence']);write(out/'progress.json',index)
        if index['gates']['B20']:
            source=ROOT/'runs/smooth_prespin_B20_new_v1';x=np.load(source/'replay/control_states.npz')['states'];u=np.load(source/'replay/commands.npz')['driver_radps']
            b=problem('B',20);c=problem('C',20);rb=b.interval.map(b.N)(x[:-1,:17].T,u[:,:4].T);rc=c.interval.map(c.N)(x[:-1].T,u.T)
            error=float(np.max(np.abs(np.asarray(rb[0])-np.asarray(rc[0])[:17])))
            power=float(max(np.max(np.abs(np.asarray(rb[k])-np.asarray(rc[k]))) for k in [2,3]))
            write(out/'C20_zero_tail_reference.json',dict(passed=error<1e-12 and power<1e-12,state_error=error,power_error_W=power,reference=str(source.relative_to(ROOT)),new_original_plant_flights=0))
        index['status']='completed';write(out/'result.json',index)
    except Exception:
        index['status']='execution_failed';write(out/'result.json',index);(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise


if __name__=='__main__':main()
