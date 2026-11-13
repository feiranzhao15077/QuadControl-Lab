"""No new optimization: remove only the selected C tail input at 0.5ms."""
import os
for n in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:os.environ[n]='1'
import hashlib
import json
import sys
import traceback
from pathlib import Path
import numpy as np
from prespin_braking_run import replay,snapshot
from prespin_braking_model import Problem
from offline_pitch_model import ROOT,read,write
from offline_pitch_run import trajectory_difference


def main():
    batch=read(ROOT/'runs/prespin_braking_batch_v1/result.json');assert batch['status']=='completed'
    out=ROOT/'runs/prespin_tail_ablation_v1';out.mkdir(exist_ok=False)
    plan=read(ROOT/'configs/prespin_tail_ablation_plan.json');write(out/'ablation_plan.json',plan)
    snapshot(out);(out/'ablation_source.py').write_bytes(Path(__file__).read_bytes())
    manifest=dict(status='running',simulation_count=0,cases=[],python=sys.version)
    write(out/'manifest.json',manifest)
    try:
        for item in batch['selected']:
            if item['vehicle']!='C':continue
            ms=item['window_ms'];source=ROOT/item['path'];drivers=np.load(source/'replay/commands.npz')['driver_radps']
            hp=ROOT/next(i['path'] for i in batch['half'] if i['vehicle']=='C' and i['window_ms']==ms)
            on=read(hp/'result.json');on_states=np.load(hp/'replay/control_states.npz')['states']
            row=dict(window_ms=ms,C_candidate=item['path'],C_half_path=str(hp.relative_to(ROOT)),C_half_passed=on['passed'])
            if np.max(np.abs(drivers[:,4]))==0:
                row.update(reused_existing_zero_tail=True,summary=on['summary'],passed=on['passed'],energy_saved_J=0.,
                    difference=trajectory_difference(on_states,on_states),source_replay=str((hp/'replay').relative_to(ROOT)))
            else:
                p=Problem('B',ms/1000);zero=drivers.copy();zero[:,4]=0
                assert np.array_equal(zero[:,:4],drivers[:,:4])
                summary,x=replay(p,zero,out/f'zero_tail_{ms}',dt=.0005)
                row.update(reused_existing_zero_tail=False,summary=summary,passed=summary['passed'],
                    energy_saved_J=on['summary']['model_electric_energy_J']-summary['model_electric_energy_J'],
                    difference=trajectory_difference(on_states,x),source_replay=str((out/f'zero_tail_{ms}').relative_to(ROOT)))
                manifest['simulation_count']+=1
            row['input_hashes']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [source/'replay/commands.npz',hp/'result.json',hp/'replay/control_states.npz']}
            manifest['cases'].append(row);write(out/'progress.json',manifest)
        manifest['status']='completed';write(out/'result.json',manifest)
        print(json.dumps(manifest),flush=True)
    except Exception:
        manifest['status']='failed';(out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
    finally:write(out/'manifest.json',manifest)


if __name__=='__main__':main()
