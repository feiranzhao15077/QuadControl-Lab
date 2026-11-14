"""Three explicitly post-observation numerical refinements; no controller edits."""
import json
import traceback
import numpy as np
from single_axis_dynamic import ROOT, read, write, snapshot, flight


def main():
    supplement = read(ROOT/'configs/single_axis_refinement_supplement.json')
    plan = read(ROOT/'configs/single_axis_dynamic_plan.json')
    out = ROOT/'runs/single_axis_refinement_v1'; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    write(out/'supplement.json', supplement)
    assert read(ROOT/supplement['base']/'manifest.json')['status'] == 'completed'
    manifest = dict(status='running', new_physical_flights=0)
    write(out/'manifest.json', manifest)
    rows = []
    try:
        for group in supplement['runs']:
            result = flight(plan, out/f'{group}_0p5ms', group, supplement['physics_dt_s'])
            manifest['new_physical_flights'] += 1
            write(out/'manifest.json', manifest)
            full = np.load(ROOT/supplement['base']/f'{group}_1ms'/'trajectory.npz')['samples']
            half = np.load(out/f'{group}_0p5ms'/'trajectory.npz')['samples'][::2]
            diff = dict(passed=False)
            if full.shape == half.shape:
                dots = np.abs(np.sum(full[:, 7:11]*half[:, 7:11], axis=1))
                diff = dict(position_m=float(np.linalg.norm(full[:, 1:4]-half[:, 1:4], axis=1).max()),
                    attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(dots, -1, 1))).max()),
                    rate_radps=float(np.linalg.norm(full[:, 11:14]-half[:, 11:14], axis=1).max()),
                    energy_relative=float(abs(full[-1, 21]-half[-1, 21])/half[-1, 21]))
                diff['passed'] = all(diff[k] <= plan['acceptance']['dt_'+k] for k in diff)
            rows.append(dict(group=group, refinement=diff, task_passed=result['task_passed'], near_level=result['near_level_passed']))
            write(out/'results.json', rows)
            print(json.dumps(rows[-1]), flush=True)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        write(out/'manifest.json', manifest)


if __name__ == '__main__':
    main()
