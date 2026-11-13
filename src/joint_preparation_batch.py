"""Six predeclared optimizations, baseline embedding and gated original replays."""
import os
for name in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[name] = '1'
import subprocess
import sys
import traceback
from pathlib import Path
from offline_pitch_model import ROOT, read, write


def run(stage, vehicle, seed=0, source=None):
    suffix = f'{vehicle}{seed}' if stage == 'solve' else f'{vehicle}_{stage}'
    out = ROOT / 'runs' / f'joint_preparation_{suffix}_v1'
    assert not out.exists(), f'Never overwrite an existing experiment: {out}'
    args = [sys.executable, str(ROOT / 'src/joint_preparation.py'), stage, '--vehicle', vehicle,
            '--seed', str(seed), '--out', str(out)]
    if source:
        args += ['--source', str(source)]
    print('START ' + out.name, flush=True)
    with (ROOT / 'runs' / (out.name + '.console.log')).open('w', encoding='utf-8') as f:
        subprocess.run(args, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, check=True)
    r = read(out / 'result.json')
    print('DONE ' + out.name + ' ' + str(r.get('return_status', r.get('passed'))) + ' ' + str(r.get('public_candidate', '')), flush=True)
    return out


def rank(folder):
    r = read(folder / 'result.json')
    return (not r.get('public_candidate', False), r.get('actual_max_task_violation', float('inf')), folder.name)


def main():
    out = ROOT / 'runs/joint_preparation_batch_v1'
    out.mkdir(exist_ok=False)
    plan = read(ROOT / 'configs/joint_preparation_plan.json')
    write(out / 'plan.json', plan)
    (out / 'source.py').write_bytes(Path(__file__).read_bytes())
    result = dict(status='running', solves=[], baseline=None, selected={}, half=[], tailoff=None)
    pools = {}
    save = lambda: write(out / 'progress.json', result)
    try:
        for v in 'AB':
            pools[v] = []
            for seed in [0, 1]:
                p = run('solve', v, seed)
                pools[v].append(p)
                result['solves'].append(str(p.relative_to(ROOT)))
                save()
        eligible = []
        for p in pools['B']:
            checks = read(p / 'result.json').get('summary', {}).get('checks', {})
            if all(checks.get(k, False) for k in ['completed', 'preparation_tube', 'power', 'no_governor', 'no_clipping']):
                eligible.append(p)
        bsource = min(eligible, key=rank) if eligible else ROOT / plan['sources']['B0']
        result['B_seed_source'] = str(bsource.relative_to(ROOT))
        baseline = run('baseline', 'C', source=bsource)
        result['baseline'] = str(baseline.relative_to(ROOT))
        pools['C'] = [baseline]
        save()
        for seed in [0, 1]:
            p = run('solve', 'C', seed, bsource if seed == 0 else None)
            pools['C'].append(p)
            result['solves'].append(str(p.relative_to(ROOT)))
            save()
        for v in 'ABC':
            chosen = min(pools[v], key=rank)
            r = read(chosen / 'result.json')
            result['selected'][v] = dict(path=str(chosen.relative_to(ROOT)), public_candidate=r.get('public_candidate', False))
            if r.get('public_candidate', False):
                half = run('half', v, source=chosen)
                h = read(half / 'result.json')
                result['half'].append(dict(vehicle=v, path=str(half.relative_to(ROOT)), passed=h['passed']))
            save()
        selected_c = ROOT / result['selected']['C']['path']
        c = read(selected_c / 'result.json')
        c_half = next((h for h in result['half'] if h['vehicle'] == 'C'), None)
        if c_half and c_half['passed'] and c['summary']['tail_peak_midpoint_thrust_N'] > 1e-6:
            ablation = run('tailoff', 'C', source=selected_c)
            result['tailoff'] = dict(path=str(ablation.relative_to(ROOT)), passed=read(ablation / 'result.json')['passed'])
        result['status'] = 'completed'
        write(out / 'result.json', result)
        save()
    except Exception:
        result['status'] = 'execution_failed'
        write(out / 'result.json', result)
        (out / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise


if __name__ == '__main__':
    main()
