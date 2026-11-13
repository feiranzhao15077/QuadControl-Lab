"""Exactly eight frozen-prefix/control-period problems; no tuning loop."""
import os
for n in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[n]='1'
import subprocess
import sys
import traceback
from pathlib import Path
from offline_pitch_model import ROOT,read,write


def run(stage,key,ms,source=None):
    name=f'braking_feasibility_{key}_{ms}ms'+('_half' if stage=='half' else '')+'_lm_v1'
    out=ROOT/'runs'/name
    if out.exists():
        assert read(out/'manifest.json')['status']=='completed',f'incomplete prior output: {out}'
        return out
    args=[sys.executable,str(ROOT/'src/braking_feasibility.py'),stage,'--key',key,'--control-ms',str(ms),'--limited-memory','--out',str(out)]
    if source:args += ['--source',str(source)]
    print('START '+name,flush=True)
    with (ROOT/'runs'/f'{name}.console.log').open('w',encoding='utf-8') as f:subprocess.run(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
    print('DONE '+name,flush=True);return out


def main():
    out=ROOT/'runs/braking_feasibility_batch_v2';out.mkdir(exist_ok=False)
    plan=read(ROOT/'configs/braking_feasibility_plan.json');write(out/'plan.json',plan)
    write(out/'solver_amendment.json',read(ROOT/'configs/braking_feasibility_solver_amendment.json'))
    (out/'source.py').write_bytes(Path(__file__).read_bytes());result=dict(status='running',solves=[],half=[])
    try:
        for key in plan['sources']:
            for ms in [10,5]:
                p=run('solve',key,ms);r=read(p/'result.json')
                result['solves'].append(dict(key=key,control_ms=ms,path=str(p.relative_to(ROOT)),rho=r['rho'],public_candidate=r['public_candidate'],status=r['return_status']))
                if r['public_candidate']:
                    h=run('half',key,ms,p);result['half'].append(dict(key=key,control_ms=ms,path=str(h.relative_to(ROOT)),passed=read(h/'result.json')['passed']))
                write(out/'progress.json',result)
        result['status']='completed';write(out/'result.json',result)
    except Exception:
        result['status']='execution_failed';write(out/'result.json',result)
        (out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise


if __name__=='__main__':main()
