"""Execute only the declared finite window/start list; retain every attempt."""
import os
for name in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[name]='1'
import json
import subprocess
import sys
import traceback
from pathlib import Path
from offline_pitch_model import ROOT,read,write


def run(stage,name,**kw):
    out=ROOT/'runs'/name
    if out.exists():
        assert read(out/'manifest.json')['status']=='completed',f'incomplete prior run: {out}'
        return out
    args=[sys.executable,str(ROOT/'src/prespin_braking_run.py'),stage,'--out',str(out)]
    for k,v in kw.items():args += ['--'+k,str(v)]
    print('START '+name,flush=True)
    with (ROOT/'runs'/f'{name}.console.log').open('w',encoding='utf-8') as f:
        subprocess.run(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
    print('DONE '+name,flush=True)
    return out


def main():
    out=ROOT/'runs/prespin_braking_batch_v1';out.mkdir(exist_ok=False)
    (out/'batch_source.py').write_bytes(Path(__file__).read_bytes())
    write(out/'plan.json',read(ROOT/'configs/prespin_braking_plan.json'))
    progress=dict(status='running',solves=[],selected=[],half=[],fallback=[])
    try:
        for ms in [40,30,20]:
            B=None
            for v in 'ABC':
                candidates=[]
                for seed in [0,1]:
                    kw=dict(vehicle=v,window=ms/1000,seed=seed)
                    if v=='C':kw['B']=B
                    folder=run('solve',f'prespin_braking_{v}{ms}s{seed}_v1',**kw)
                    result=read(folder/'result.json');candidates.append((folder,result))
                    progress['solves'].append(dict(path=str(folder.relative_to(ROOT)),vehicle=v,window_ms=ms,seed=seed,
                        valid=result['validated_candidate'],objective=result['objective'],solver_success=result['solver_success']))
                    write(out/'progress.json',progress)
                valid=[c for c in candidates if c[1]['validated_candidate']]
                if ms==40 and v=='A' and not valid:
                    progress.update(status='stopped',reason='A40 numerical/feasibility gate failed');write(out/'result.json',progress);return
                if v=='B':
                    B=min(valid or candidates,key=lambda c:c[1]['objective'])[0]
                if v=='C' and read(B/'result.json')['validated_candidate']:
                    fallback=run('fallback',f'prespin_braking_C{ms}_fallback_v1',vehicle='C',window=ms/1000,candidate=B)
                    result=read(fallback/'result.json');progress['fallback'].append(str(fallback.relative_to(ROOT)))
                    if result['validated_candidate']:valid.append((fallback,result))
                if valid:
                    selected=min(valid,key=lambda c:c[1]['objective'])[0]
                    half=run('half',f'prespin_braking_{v}{ms}_half_v1',vehicle=v,window=ms/1000,candidate=selected)
                    progress['selected'].append(dict(vehicle=v,window_ms=ms,path=str(selected.relative_to(ROOT))))
                    progress['half'].append(dict(vehicle=v,window_ms=ms,path=str(half.relative_to(ROOT)),passed=read(half/'result.json')['passed']))
                write(out/'progress.json',progress)
        progress['status']='completed';write(out/'result.json',progress)
    except Exception:
        progress['status']='failed';write(out/'result.json',progress)
        (out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise


if __name__=='__main__':main()
