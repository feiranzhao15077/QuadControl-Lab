"""No new flight simulation. Static calculations from cited specs plus assumptions.

Uses local stage1 force/torque equations; source development repository untouched.
"""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import json,csv,hashlib,sys,traceback
import numpy as np
from scipy.optimize import minimize
import stage1 as s

ROOT=s.ROOT
C=json.loads((ROOT/'configs/parameter_review.json').read_text())
A=C['assumptions']
CURVE=C['curve_rows']
T=np.array([r['thrust_gf']*s.G/1000 for r in CURVE])
PE=np.array([r['power_W'] for r in CURVE])
RPM=np.array([r['rpm'] for r in CURVE[:-1]])

def interp(thrust):
 if abs(thrust)<1e-8:return {'power_W':0.,'rpm':None,'current_A':0.}
 if thrust<T[0]-1e-8 or thrust>T[-1]+1e-8:return None
 return dict(power_W=float(np.interp(thrust,T,PE)),
             rpm=float(np.interp(thrust,T[:-1],RPM)) if thrust<=T[-2] else None,
             current_A=float(np.interp(thrust,T,PE)/16))

def vehicle(kind,budget,length,kappa,cap):
 parts=[];idx=['low','nominal','high'].index(budget)
 for name,masses in A['components_mass_g_low_nominal_high'].items():
  if name=='active_extra_actuators' and kind=='ground_locked':continue
  m=masses[idx]/1000
  if name=='tube_at_0p2m':m*=length/.2
  fraction=A['component_fraction_of_tail_length'][name]
  parts.append(dict(name=name,mass_kg=m,x_m=-fraction*length,
                    uniform=name in A['uniform_components']))
 mass=s.M0+sum(x['mass_kg'] for x in parts)
 cg=np.array([sum(x['mass_kg']*x['x_m'] for x in parts)/mass,0.,0.])
 I=s.I0+s.M0*s.parallel_axis(cg)
 for p in parts:
  I+=p['mass_kg']*s.parallel_axis(np.array([p['x_m'],0,0])-cg)
  if p['uniform']:I+=p['mass_kg']*s.parallel_axis(np.array([length,0.,0.]))/12
 v=s.Vehicle(mass-s.M0,length,0,cap,kappa)
 v.mass=mass;v.cg=cg;v.I=I;v.invI=np.linalg.inv(I)
 v.main_pos=s.P0-cg;v.tail_pos=np.array([-length,0.,0.])-cg
 return v,parts

def main_shaft(u):return float(np.sum(s.KAPPA*np.maximum(u[:4],0)*np.sqrt(np.maximum(u[:4],0)/s.KT)))

def endpoint_power(u):
 aux=interp(float(u[4]))
 if aux is None:return None,None
 # Main electrical efficiency is assumed; auxiliary already factory electrical input.
 return main_shaft(u)/.9+aux['power_W']+1.32,main_shaft(u)/.7+aux['power_W']+1.32

def cap_extreme(v,alpha,direction,cap_W,name,trials):
 """Feasible search only, sampled tail thrust. No global-optimality claim.

 Below manufacturer first thrust row omitted except OFF; no extrapolation.
 Main power is convex, main eta assumed0.8; servo electrical1.32W assumed steady.
 """
 B=v.matrix(alpha);targets=np.array([v.mass*s.G,0,0]);E=B[[2,3,5],:4]
 best=None
 samples=np.r_[0.,np.linspace(T[0],v.tail_max_N,15)] if v.tail_max_N>=T[0] else [0.]
 for tail in samples:
  trial=dict(name=name,power_cap_W=cap_W,direction=direction,tail_N=float(tail))
  aux=interp(tail);b=targets-B[[2,3,5],4]*tail
  # Solve main-only equality LP with fixed tail first.
  from scipy.optimize import linprog
  lin=linprog(-direction*B[4,:4],A_eq=E,b_eq=b,bounds=[(0,s.TMAX)]*4,method='highs')
  if not lin.success:
   trials.append(trial|dict(status='main_force_infeasible',message=lin.message));continue
  servo_power=1.32 if v.added_mass_kg else 0.
  cost=lambda u:main_shaft(np.r_[u,tail])/.8+aux['power_W']+servo_power
  if cost(lin.x)<=cap_W+1e-7:main=lin.x
  else:
   cons=[{'type':'eq','fun':lambda u:E@u-b}, {'type':'ineq','fun':lambda u:cap_W-cost(u)}]
   r=minimize(lambda u:-direction*(B[4,:4]@u),lin.x,
     method='SLSQP',bounds=[(0,s.TMAX)]*4,constraints=cons,options={'maxiter':100,'ftol':1e-9})
   if not r.success or np.max(np.abs(E@r.x-b))>1e-6 or cost(r.x)>cap_W+1e-5:
    trials.append(trial|dict(status='power_search_not_feasible_or_not_converged',message=r.message));continue
   main=r.x
  u=np.r_[main,tail];tau=float(B[4]@u)
  trials.append(trial|dict(status='feasible',message='checked force/roll/yaw constraints and power cap'))
  if best is None or direction*tau>direction*best[0]:best=(tau,u,cost(main))
 return best

def execute(out):
 baseline=s.authority(s.Vehicle());abase=baseline[0]['pitch_accel_rad_s2']
 tbase=float(np.sqrt(4*np.pi/abase));rows=[];partsrows=[]
 for kind in ['ground_locked','inflight_active']:
  for budget in ['low','nominal','high']:
   for length in A['tail_lengths_m']:
    v,parts=vehicle(kind,budget,length,.012,4)
    for part in parts:partsrows.append(dict(kind=kind,budget=budget,length_m=length,**part))
    for cap in A['tail_caps_N']:
     for kappa in A['kappa_sensitivity_m']:
      v,_=vehicle(kind,budget,length,kappa,cap)
      for angle in [0,180]:
       pos,neg=s.authority(v,angle)
       ap=pos['pitch_accel_rad_s2'];an=-neg['pitch_accel_rad_s2']
       t=float(np.sqrt(2*np.pi*(1/ap+1/an)))
       plo,phi=endpoint_power(np.array(neg['thrusts_N']))
       rows.append(dict(kind=kind,budget=budget,length_m=length,tail_cap_N=cap,kappa_m=kappa,
        alpha_deg=angle,added_mass_g=v.added_mass_kg*1000,cg_x_mm=v.cg[0]*1000,
        Iyy_ratio=v.I[1,1]/s.I0[1,1],positive_accel=ap,negative_accel=an,
        ideal_flip_s=t,time_ratio=t/tbase,improves=t<tbase,
        brake_power_low_W=plo,brake_power_high_W=phi,main_thrusts_N=json.dumps(neg['thrusts_N'][:4]),tail_thrust_N=neg['thrusts_N'][4]))
 s.write_csv(out/'component_budgets.csv',partsrows)
 s.write_csv(out/'envelope.csv',rows)
 # Local source curve self-consistency and inferred values, not directly measured torque.
 curve=[]
 for tail in [4.,8.]:
  q=interp(tail);omega=q['rpm']*2*np.pi/60
  curve.append(dict(tail_N=tail,**q,kT_N_per_radps2=tail/omega**2,
     inferred_kappa_low_m=.7*q['power_W']/(omega*tail),
     inferred_kappa_high_m=.9*q['power_W']/(omega*tail)))
 s.write_json(out/'curve_interpolations.json',curve)
 # Same total power ceiling sensitivity for baseline and nominal packages.
 caprows=[];trials=[]
 for name,v in [('baseline',s.Vehicle()),
     ('ground_locked_nominal',vehicle('ground_locked','nominal',.2,.014,8)[0]),
     ('inflight_active_nominal',vehicle('inflight_active','nominal',.2,.014,8)[0])]:
  for capW in A['common_power_ceiling_sensitivity_W']:
   ex=[cap_extreme(v,180,d,capW,name,trials) for d in [1,-1]]
   ok=all(e is not None and d*e[0]>0 for e,d in zip(ex,[1,-1]))
   if ok:
    ap=ex[0][0]/v.I[1,1];an=-ex[1][0]/v.I[1,1];t=float(np.sqrt(2*np.pi*(1/ap+1/an)))
   else:ap=an=t=None
   caprows.append(dict(name=name,power_cap_W=capW,feasible=ok,ap=ap,an=an,ideal_flip_s=t,
     pos_used_power_W=ex[0][2] if ex[0] else None,neg_used_power_W=ex[1][2] if ex[1] else None,
     tail_brake_N=float(ex[1][1][4]) if ex[1] else None))
 s.write_csv(out/'power_cap_sensitivity.csv',caprows)
 s.write_csv(out/'power_search_trials.csv',trials)
 geom=[]
 for l in A['tail_lengths_m']:
  d=float(np.min(np.linalg.norm(s.P0[:,:2]-[-l,0.],axis=1)))
  maxr=d-A['prop_diameter_m']/2-A['geometry_clearance_allowance_m']
  geom.append(dict(length_m=l,nearest_motor_distance_m=d,max_main_prop_diameter_m=2*maxr,
       note='necessary coplanar disk clearance only; main prop diameter unknown'))
 s.write_csv(out/'clearance_requirements.csv',geom)
 # Only invariants affected by this parameter update.
 checks=dict(factory_VI_max_error=max(abs(r['voltage_V']*r['current_A']-r['power_W']) for r in CURVE),
  source_monotonic=bool(np.all(np.diff(T)>0)),known_nominal_parts_g=16.4+6+6.8,
  no_low_thrust_power_extrapolation=interp(1.) is None,baseline_ideal_flip_s=tbase,
  minimum_inertia_eigenvalue=min(np.linalg.eigvalsh(vehicle(k,b,l,.012,4)[0].I)[0]
   for k in ['ground_locked','inflight_active'] for b in ['low','nominal','high'] for l in A['tail_lengths_m']))
 assert checks['factory_VI_max_error']<1e-8 and checks['source_monotonic'] and checks['minimum_inertia_eigenvalue']>0
 checks['passed']=True;s.write_json(out/'checks.json',checks)
 selected=[r for r in rows if r['length_m']==.2 and r['alpha_deg']==180 and r['kappa_m']==.014]
 s.write_json(out/'selected_cases.json',selected)
 return dict(static_cases=len(rows),source_curve_rows=len(CURVE),power_ceiling_cases=len(caprows),checks=checks)

if __name__=='__main__':
 out=ROOT/'runs'/(datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')+'_parameter_review')
 out.mkdir(exist_ok=False);meta={'status':'running','evidence':'static conditional calculations; no new flight simulation',
      'python':sys.version,'config':C}
 for p in [Path(__file__),ROOT/'src/stage1.py',ROOT/'configs/parameter_review.json']:
  (out/p.name).write_bytes(p.read_bytes());meta[p.name+'_sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
 try:meta['result']=execute(out);meta['status']='completed'
 except Exception:meta['status']='failed';(out/'error.txt').write_text(traceback.format_exc());raise
 finally:s.write_json(out/'run.json',meta);print(out);print(json.dumps(meta.get('result'),indent=2))
