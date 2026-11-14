"""The predeclared extended-dwell legacy controls; frozen physical runner."""
import argparse
from copy import deepcopy
import sys
from full_inversion_baseline import ROOT, read, write, original_main, MidpointPlant, PredictiveRateController, vehicle_factory


def build_protocol(batch):
    plan = read(ROOT / 'configs/longer_inversion_plan.json')
    p = deepcopy(read(ROOT / plan['source'] / 'protocol.json'))
    p['protocol_id'] = 'longer_inversion_' + batch + '_v1'
    p['longer_plan'] = plan
    p['study_plan']['timing_assumption']['inverted_dwell_s'] = plan['dwell_s']
    b = p['baseline_protocol']
    b.update(protocol_id=p['protocol_id'], inverted_dwell_s=plan['dwell_s'], duration_s=16.1,
             scope='Legacy controller at predeclared extended0.30s dwell; no new joint optimizer')
    p['cases'] = deepcopy(p['cases'][:3])
    for c in p['cases']:
        c['id'] = f"longer_inversion_{c['vehicle']}_{batch}"
        c['physics_dt_s'] = .001 if batch == 'base' else .0005
        c['motion']['segments'][1]['duration_s'] = plan['dwell_s']
        c['motion']['level'] = 'extended_030'
    return p


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('batch', choices=['base','half'])
    batch = ap.parse_args().batch
    p = build_protocol(batch)
    path = ROOT / f'configs/longer_inversion_{batch}.json'
    with path.open('x', encoding='utf-8', newline='\n') as f:
        import json
        json.dump(p, f, ensure_ascii=False, indent=2)
    sys.argv = [sys.argv[0], '--protocol', str(path), '--out', str(ROOT / f'runs/longer_inversion_{batch}_v1')]
    original_main(MidpointPlant, PredictiveRateController, vehicle_factory)


if __name__ == '__main__':
    main()
