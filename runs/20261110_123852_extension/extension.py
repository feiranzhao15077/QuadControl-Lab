"""Targeted follow-up to first completed run; does not rerun the original scan."""
import sys, json, csv, hashlib, traceback
from pathlib import Path
from datetime import datetime,timezone,timedelta
import numpy as np
import stage1 as s

def execute(parent,out):
    configs={name:s.Vehicle(**s.A[name]) for name in ['nominal','light_probe']}
    summaries=[]
    for name,v in configs.items():
      p,n=s.authority(v,180); ap=p['pitch_accel_rad_s2']; an=-n['pitch_accel_rad_s2']
      t1=np.sqrt(2*np.pi/(ap*(1+ap/an))); t2=ap/an*t1; dt=s.A['dt_s']
      counts=[round(t1/dt),round(t2/dt),round(.15/dt)]
      blocks=list(zip(counts,[np.array(p['thrusts_N']),np.array(n['thrusts_N']),np.zeros(5)]))
      for lag in s.A['motor_lag_pairs_s']:
       for drag in s.A['drag_cases']:
        ident=f'flip180_{name}_lag{lag[0]:.2f}_{drag["name"]}'
        rows,z=s.simulate(v,180,blocks,lag,drag,dt,initial=s.hover(v))
        z.update(id=ident,vehicle=s.asdict(v),lag_s=lag,drag=drag,alpha_deg=180,
          ideal_flip_time_s=float(t1+t2),pulse_durations_s=[counts[0]*dt,counts[1]*dt],
          success=z['final_error_to_inverted_deg']<=5 and z['final_rate_rad_s']<=.5,
          label='fixed_alpha180_open_loop_inverted_arrival_no_recovery')
        s.write_csv(out/(ident+'.csv'),rows); summaries.append(z)
    s.write_json(out/'dynamic_summary.json',summaries)
    # Fixed tail load directly solves four main forces; infeasible negative solutions retained.
    hover_rows=[]
    for name,v in configs.items():
      B=v.matrix(0); idx=[2,3,4,5]
      for tail in np.arange(0,4.001,.25):
        main=np.linalg.solve(B[idx,:4],np.array([v.mass*s.G,0,0,0])-B[idx,4]*tail)
        ok=bool(np.min(main)>=-1e-9 and np.max(main)<=s.TMAX+1e-9)
        hover_rows.append(dict(name=name,tail_N=float(tail),feasible=ok,
           **{f'T{i}_N':float(t) for i,t in enumerate(main)},
           shaft_proxy_W=s.shaft_power(np.r_[main,tail],v) if ok else '',
           failure_reason='' if ok else 'negative or over-limit main thrust; never clipped'))
    s.write_csv(out/'hover_fixed_tail.csv',hover_rows)
    # Reuse recorded extrema to derive ideal bang-bang time at each fixed direction.
    rows=list(csv.DictReader((parent/'authority_scan.csv').open()))
    pairs={}
    for r in rows:
        key=tuple(r[k] for k in ['added_mass_kg','tail_length_m','tail_max_N','alpha_deg'])
        pairs.setdefault(key,{})[r['direction']]=float(r['pitch_accel_rad_s2'])
    tbase=json.loads((parent/'dynamic_summary.json').read_text())[0]['ideal_flip_time_s']
    time_rows=[]
    for key,v in pairs.items():
        t=float(np.sqrt(2*np.pi*(1/v['positive']+1/v['negative'])))
        time_rows.append(dict(zip(['added_mass_kg','tail_length_m','tail_max_N','alpha_deg'],key))|
            dict(ideal_flip_s=t,time_ratio=t/tbase,improves=t<tbase))
    s.write_csv(out/'ideal_flip_scan.csv',time_rows)
    # Exact geometric limit with equal main/tail reaction ratio, nonbinding upper limits.
    checks=[]
    for name,v in configs.items():
        a=s.L0/np.sqrt(2); W=v.mass*s.G
        tail=1.; main=np.array([0,tail/2,(W-tail)/2,(W-2*tail)/2])
        # FR=0, FL=Ta/2, RL=(W-Ta)/2, RR=(W-2Ta)/2 balances roll/yaw.
        w=v.matrix(0)@np.r_[main,tail]
        expected=(a+v.cg[0])*W+(v.tail_length_m-2*a)*tail
        checks.append(dict(name=name,analytic_pitch_error=float(abs(w[4]-expected)),
             constraint_error=float(np.max(np.abs(w[[2,3,5]]-[W,0,0])))))
    # The above construction has correct sum W-Ta: verify independent formula and constraints.
    s.write_json(out/'analytic_checks.json',checks)
    if max(max(x['analytic_pitch_error'],x['constraint_error']) for x in checks)>1e-8:
        raise RuntimeError('Analytic check failed')
    return {'dynamic_cases':len(summaries),'dynamic_passes':sum(x['success'] for x in summaries),
            'hover_cases':len(hover_rows),'derived_flip_cases':len(time_rows)}

if __name__=='__main__':
    parent=Path(sys.argv[1]).resolve()
    stamp=datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
    out=s.ROOT/'runs'/(stamp+'_extension'); out.mkdir(exist_ok=False)
    meta={'status':'running','parent':str(parent),'scope':'targeted fixed alpha180 / compensation follow-up'}
    for file in [Path(__file__),s.ROOT/'src/stage1.py',s.ROOT/'configs/stage1.json']:
        (out/file.name).write_bytes(file.read_bytes());meta[file.name+'_sha256']=hashlib.sha256(file.read_bytes()).hexdigest()
    try:
        meta['result']=execute(parent,out);meta['status']='completed'
    except Exception:
        meta['status']='failed';(out/'error.txt').write_text(traceback.format_exc());raise
    finally:
        s.write_json(out/'run.json',meta);print(out);print(json.dumps(meta.get('result'),indent=2))
