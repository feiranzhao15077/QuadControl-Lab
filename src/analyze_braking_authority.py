"""Reproduce the local-authority comparison without new solves or flights."""
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
out=ROOT/'runs/braking_authority_v1'
results=json.loads((out/'results.json').read_text())
comparison=[];lines=[]
for horizon in [.01,.09,.18]:
    d={r['vehicle']:r for r in results if r['window_s']==horizon}
    a,b,c=[d[v]['braking_acceleration_proxy_radps2'] for v in 'ABC']
    row=dict(window_s=horizon,C_vs_B_percent=100*(c/b-1),C_vs_A_percent=100*(c/a-1),checked=all(r['numerically_checked'] for r in d.values()))
    comparison.append(row)
    lines.append(f"| {horizon*1000:.0f} | {a:.3f} | {b:.3f} | {c:.3f} | {row['C_vs_B_percent']:+.2f}% | {row['C_vs_A_percent']:+.2f}% | {row['checked']} |")
failed=[dict(vehicle=r['vehicle'],window_s=r['window_s'],refinement=r['refinement']) for r in results if not r['numerically_checked']]
derived=dict(comparison=comparison,failed_numerical_checks=failed,flight_count=0,optimization_count=27)
assert json.loads((out/'derived.json').read_text())==derived
(out/'table.md').write_text('| Window ms | A | B | C | C vs B | C vs A | Checked |\n|---|---:|---:|---:|---:|---:|---|\n'+'\n'.join(lines)+'\n',encoding='utf-8',newline='\n')
files=[Path(__file__),out/'results.json',out/'derived.json',out/'table.md',ROOT/'docs/braking_authority_report.md']
(out/'report_hashes.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2),encoding='utf-8',newline='\n')
print('Saved-data comparison reproduced; no simulations rerun.')
