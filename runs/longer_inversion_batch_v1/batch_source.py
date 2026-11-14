"""Sequential equal-budget solves, with every child console and exit status retained."""
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from longer_inversion_model import ROOT, read, write


def main():
    gate = read(ROOT / 'runs/longer_inversion_preflight_v1/verification.json')
    assert gate['passed'] and gate['joint_solves_required']
    out = ROOT / 'runs/longer_inversion_batch_v1'
    out.mkdir(exist_ok=False)
    (out / 'batch_source.py').write_bytes(Path(__file__).read_bytes())
    rows = []
    for seed in [0, 1]:
        for vehicle in 'ABC':
            name = f'longer_inversion_{vehicle}{seed}_v1'
            command = [sys.executable, str(ROOT/'src/longer_inversion_run.py'), 'solve',
                       '--vehicle', vehicle, '--seed', str(seed), '--out', str(ROOT/'runs'/name)]
            print(json.dumps(dict(start=name, utc=datetime.now(timezone.utc).isoformat())), flush=True)
            with (out / f'{name}.console.log').open('w', encoding='utf-8') as log:
                code = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
            row = dict(run=name, exit_code=code, utc=datetime.now(timezone.utc).isoformat())
            if (ROOT/'runs'/name/'result.json').exists():
                result = read(ROOT/'runs'/name/'result.json')
                row.update(return_status=result['return_status'], rho=result['rho'],
                           validated_candidate=result['validated_candidate'])
            rows.append(row)
            write(out/'progress.json', rows); print(json.dumps(row), flush=True)
            if code:
                write(out/'manifest.json', dict(status='stopped_on_implementation_error', runs=rows))
                return
    write(out/'manifest.json', dict(status='completed', runs=rows))


if __name__ == '__main__':
    main()
