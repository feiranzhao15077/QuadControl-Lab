"""Stage-1 conditional feasibility, not a flight controller or hardware prediction.

ENU world, FLU body; q=(w,x,y,z), body->world. All run directories are new.
LPs are offline actuator feasibility calculations, never deployed control allocation.
"""
from pathlib import Path
from dataclasses import dataclass, asdict
from datetime import datetime, timezone, timedelta
import hashlib, json, csv, sys, traceback, platform, subprocess
import numpy as np
import scipy
from scipy.optimize import linprog
import yaml

ROOT = Path(__file__).resolve().parents[1]
C = json.loads((ROOT/'configs/stage1.json').read_text(encoding='utf-8'))
A = C['research_assumptions']
BASE = yaml.safe_load((ROOT/'sources/quad_params.yaml').read_text(encoding='utf-8-sig'))
G = BASE['environment']['gravity_mps2']
M0 = BASE['body']['mass_kg']
L0 = BASE['frame']['arm_length_m']
I0 = np.diag([float(BASE['body']['inertia_kgm2'][k]) for k in ['Ixx','Iyy','Izz']])
KT = float(BASE['motor']['thrust_coefficient_kT_N_per_radps2'])
KQ = float(BASE['motor']['torque_coefficient_kQ_Nm_per_radps2'])
KAPPA = KQ/KT
TMAX = KT*BASE['motor']['omega_max_radps']**2
SPINS = np.array([-1,1,-1,1])
P0 = L0/np.sqrt(2)*np.array([[1,-1,0],[1,1,0],[-1,1,0],[-1,-1,0]])

def write_json(path, obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')

def write_csv(path, rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def parallel_axis(r):
    return np.dot(r,r)*np.eye(3)-np.outer(r,r)

@dataclass
class Vehicle:
    added_mass_kg: float = 0
    tail_length_m: float = 0.35
    tail_height_m: float = 0
    tail_max_N: float = 0
    reaction_ratio_m: float = A['tail_reaction_ratio_m']

    def __post_init__(self):
        self.mass=M0+self.added_mass_kg
        tip=np.array([-self.tail_length_m,0.,self.tail_height_m])
        mt=self.added_mass_kg*A['tip_mass_fraction']
        mb=self.added_mass_kg*A['boom_mass_fraction']
        self.cg=(mt*tip+mb*tip/2)/self.mass
        self.I=(I0+M0*parallel_axis(self.cg)+mt*parallel_axis(tip-self.cg)
                +mb*parallel_axis(tip/2-self.cg)+mb*parallel_axis(tip)/12)
        self.main_pos=P0-self.cg
        self.tail_pos=tip-self.cg
        self.invI=np.linalg.inv(self.I)

    def matrix(self, alpha_deg):
        """6x5 body wrench per unit thrust, force first then torque."""
        a=np.deg2rad(alpha_deg)
        d=np.array([np.sin(a),0.,np.cos(a)])
        d[np.abs(d)<1e-14]=0
        B=np.zeros((6,5)); B[2,:4]=1
        B[3:,:4]=np.cross(self.main_pos,np.array([0.,0.,1.])).T
        B[5,:4]-=SPINS*KAPPA
        B[:3,4]=d
        B[3:,4]=np.cross(self.tail_pos,d)-A['tail_spin_sign']*self.reaction_ratio_m*d
        return B

    @property
    def bounds(self):
        return [(0.,TMAX)]*4+[(0.,self.tail_max_N)]

def solve(v, alpha, rows, target, objective=None):
    B=v.matrix(alpha)
    result=linprog(np.zeros(5) if objective is None else objective,
                   A_eq=B[rows,:],b_eq=target,bounds=v.bounds,method='highs')
    return result, B

def authority(v, alpha=0):
    """Hold body Fz=weight, roll/yaw torque=0; Fx is recorded, not constrained."""
    B=v.matrix(alpha); outputs=[]
    for sign in [1,-1]:
        r,_=solve(v,alpha,[2,3,5],[v.mass*G,0,0],-sign*B[4])
        if not r.success:
            outputs.append({'feasible':False,'status':r.message}); continue
        u=r.x; w=B@u
        outputs.append({'feasible':True,'thrusts_N':u.tolist(),
                        'pitch_torque_Nm':float(w[4]),'pitch_accel_rad_s2':float(w[4]/v.I[1,1]),
                        'Fx_N':float(w[0]),'shaft_proxy_W':shaft_power(u,v),
                        'constraint_residual':float(np.max(np.abs(w[[2,3,5]]-[v.mass*G,0,0])))})
    return outputs

def shaft_power(u,v,ratio=1.):
    """Quasi-steady Q*omega proxy. Does not include acceleration power/inflow."""
    u=np.maximum(u,0)
    return float(np.sum(KAPPA*u[:4]*np.sqrt(u[:4]/KT))+
                 v.reaction_ratio_m*u[4]*np.sqrt(u[4]/(KT*ratio)))

def hover(v):
    r,B=solve(v,0,[2,3,4,5],[v.mass*G,0,0,0],np.array([0.,0.,0.,0.,1.]))
    if not r.success: raise ValueError('No upright trim: '+r.message)
    return r.x

def qmul(q,p):
    return np.r_[q[0]*p[0]-q[1:]@p[1:],q[0]*p[1:]+p[0]*q[1:]+np.cross(q[1:],p[1:])]

def rotation(q):
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])

def rhs(v,B,state,command,lag,drag):
    """13 rigid-body states plus five thrust states (first-order in thrust)."""
    q=state[6:10]; omega=state[10:13]; R=rotation(q)
    tau=np.array(lag[:1]*4+lag[1:])
    actual=np.where(tau>0,state[13:18],command)
    wrench=B@actual
    cda=drag['base_CdA_m2']+(drag['extra_CdA_m2'] if v.added_mass_kg else 0)
    speed=np.linalg.norm(state[3:6])
    fd=-0.5*A['rho_kg_m3']*cda*speed*state[3:6]
    torque=wrench[3:]-drag['angular_damping_Nm_per_rad_s']*omega
    d=np.zeros(18); d[:3]=state[3:6]
    d[3:6]=(R@wrench[:3]+fd)/v.mass+np.array([0.,0.,-G])
    d[6:10]=0.5*qmul(q,np.r_[0.,omega])
    d[10:13]=v.invI@(torque-np.cross(omega,v.I@omega))
    np.divide(command-state[13:18],tau,out=d[13:18],where=tau>0)
    return d

def simulate(v, alpha, blocks, lag, drag, dt, inverted=False, initial=None):
    """Commands are held per step; every event is an integer step boundary."""
    B=v.matrix(alpha); state=np.zeros(18)
    state[6:10]=[0,0,1,0] if inverted else [1,0,0,0]
    state[13:18]=np.zeros(5) if initial is None else initial
    rec=[]; step=0; energy=0.
    for count,cmd in blocks:
        for _ in range(count):
            actual=np.where(np.array(lag[:1]*4+lag[1:])>0,state[13:18],cmd)
            w=B@actual; R=rotation(state[6:10]); pw=shaft_power(actual,v)
            rec.append(dict(time_s=step*dt,**{f'x{i}':float(x) for i,x in enumerate(state[:13])},
                tilt_from_upright_deg=float(np.rad2deg(np.arccos(np.clip(R[2,2],-1,1)))),
                pitch_phase_deg=float(np.rad2deg(2*np.arctan2(state[8],state[6]))),
                shaft_proxy_W=pw,shaft_proxy_energy_J=energy,
                **{f'T{i}_N':float(x) for i,x in enumerate(actual)},
                **{f'cmd{i}_N':float(x) for i,x in enumerate(cmd)},
                **{f'wrench{i}':float(x) for i,x in enumerate(w)}))
            f=lambda s:rhs(v,B,s,cmd,lag,drag)
            k1=f(state); k2=f(state+dt*k1/2); k3=f(state+dt*k2/2); k4=f(state+dt*k3)
            state+=dt*(k1+2*k2+2*k3+k4)/6
            state[6:10]/=np.linalg.norm(state[6:10])
            energy+=pw*dt; step+=1
    # Exact final sample (energies use left-rectangle integration at dt).
    R=rotation(state[6:10]); err=float(np.rad2deg(2*np.arccos(np.clip(abs(state[8]),0,1))))
    return rec,dict(final_state=state[:13].tolist(),duration_s=step*dt,
        final_error_to_inverted_deg=err,final_rate_rad_s=float(np.linalg.norm(state[10:13])),
        altitude_change_m=float(state[2]),shaft_proxy_energy_J=energy)

def flip(v,lag,drag,dt):
    ap,an=authority(v,0); p=ap['pitch_accel_rad_s2']; n=-an['pitch_accel_rad_s2']
    t1=np.sqrt(2*np.pi/(p*(1+p/n))); t2=p/n*t1
    counts=[int(round(t1/dt)),int(round(t2/dt)),int(round(.15/dt))]
    blocks=list(zip(counts,[np.array(ap['thrusts_N']),np.array(an['thrusts_N']),np.zeros(5)]))
    rows,s=simulate(v,0,blocks,lag,drag,dt,initial=hover(v))
    s.update(ideal_flip_time_s=float(t1+t2),pulse_durations_s=[counts[0]*dt,counts[1]*dt],
        success=s['final_error_to_inverted_deg']<=A['flip_attitude_error_limit_deg'] and s['final_rate_rad_s']<=A['flip_rate_limit_rad_s'],
        label='open_loop_inverted_arrival_only_no_recovery_or_hover',lag_s=lag,drag=drag,vehicle=asdict(v))
    return rows,s

def run(out):
    baseline=Vehicle(); nominal=Vehicle(**A['nominal']); light=Vehicle(**A['light_probe'])
    b=authority(baseline); base_acc=b[0]['pitch_accel_rad_s2']
    write_json(out/'baseline.json',dict(mass_kg=M0,I_kgm2=I0.tolist(),kT=KT,kQ=KQ,
        motor_max_N=TMAX,hover_per_motor_N=M0*G/4,authority=b))
    scan=[]
    for dm in A['mass_grid_kg']:
      for length in A['tail_length_grid_m']:
       for tmax in A['tail_thrust_grid_N']:
        v=Vehicle(dm,length,0,tmax)
        for angle in [0,180]:
            res=authority(v,angle)
            for direction,r in zip(['positive','negative'],res):
                scan.append(dict(added_mass_kg=dm,tail_length_m=length,tail_max_N=tmax,alpha_deg=angle,
                    direction=direction,feasible=r['feasible'],pitch_accel_rad_s2=abs(r.get('pitch_accel_rad_s2',0)),
                    accel_ratio=abs(r.get('pitch_accel_rad_s2',0))/base_acc,Iyy_kgm2=v.I[1,1],
                    shaft_proxy_W=r.get('shaft_proxy_W',''),thrusts_N=json.dumps(r.get('thrusts_N',[]))))
    write_csv(out/'authority_scan.csv',scan)
    # Exact inverted force/moment balance: Fx=0 implies tail alpha=180 (or off).
    inverted=[]
    for dm in A['mass_grid_kg']:
     for length in A['tail_length_grid_m']:
      for h in A['tail_height_grid_m_for_trim']:
       v=Vehicle(dm,length,h,30.) # very generous thrust, not a candidate motor
       r,_=solve(v,180,[2,3,4,5],[-v.mass*G,0,0,0])
       inverted.append(dict(added_mass_kg=dm,tail_length_m=length,tail_height_m=h,
         tail_max_N=30.,feasible=bool(r.success),solver_status=int(r.status),message=r.message))
    write_csv(out/'inverted_trim.csv',inverted)
    trims=[]
    for name,v in [('baseline',baseline),('nominal',nominal),('light_probe',light)]:
      for alpha in A['authority_tilt_angles_deg']:
        for direction,r in zip(['positive','negative'],authority(v,alpha)):
            trims.append(dict(name=name,alpha_deg=alpha,direction=direction,**r))
    write_json(out/'mode_authority.json',trims)
    # Minimum total thrust trim at prescribed pitch, scanning angle at 1 degree.
    attitude=[]
    for h in A['tail_height_grid_m_for_trim']:
      v=Vehicle(.15,.35,h,8.)
      for pitch in [-180,-150,-120,-90,-60,-30,0,30,60,90,120,150,180]:
       for reach in [90,180,360]:
        best=None; theta=np.deg2rad(pitch)
        target=[-v.mass*G*np.sin(theta),v.mass*G*np.cos(theta),0,0,0]
        for alpha in range(reach+1):
            r,B=solve(v,alpha,[0,2,3,4,5],target,np.ones(5))
            if r.success and (best is None or r.fun<best[0]): best=(r.fun,alpha,r.x)
        attitude.append(dict(height_m=h,pitch_deg=pitch,range_deg=reach,feasible=best is not None,
            chosen_alpha_deg=best[1] if best else '',thrusts_N=json.dumps(best[2].tolist()) if best else ''))
    write_csv(out/'attitude_trim.csv',attitude)
    summary=[]
    for name,v in [('baseline',baseline),('nominal',nominal),('light_probe',light)]:
     for lag in A['motor_lag_pairs_s']:
      for drag in A['drag_cases']:
        ident=f'flip_{name}_lag{lag[0]:.2f}_{drag["name"]}'
        rows,s=flip(v,lag,drag,A['dt_s']); s['id']=ident
        write_csv(out/(ident+'.csv'),rows); summary.append(s)
    # Explicit failed idea: tail alone supports inverted vehicle with no torque compensation.
    for name,v,alpha,cmd in [('baseline_ballistic',baseline,0,np.zeros(5)),
            ('nominal_inverted_tail_only',nominal,180,np.array([0,0,0,0,A['inverted_probe_tail_N']]))]:
        rows,s=simulate(v,alpha,[(300,cmd)],[0,0],A['drag_cases'][0],.001,inverted=True)
        s.update(id=name,label='inverted_initial_state_no_feedback',vehicle=asdict(v))
        write_csv(out/(name+'.csv'),rows); summary.append(s)
    write_json(out/'dynamic_summary.json',summary)
    # Independent physics checks and one step-size convergence comparison.
    checks={}
    rows,free=simulate(baseline,0,[(300,np.zeros(5))],[0,0],A['drag_cases'][0],.001)
    checks['freefall_z_error_m']=abs(free['altitude_change_m']+G*.3**2/2)
    B=baseline.matrix(0); checks['hover_wrench_error']=float(np.max(np.abs(B@hover(baseline)-[0,0,M0*G,0,0,0])))
    checks['baseline_pitch_acceleration_formula_error']=abs(base_acc-(L0/np.sqrt(2))*M0*G/I0[1,1])
    checks['all_lp_constraints_max_residual']=max(r.get('constraint_residual',0) for a in trims for r in [a])
    # Same event times at both dt values, so convergence does not change the command.
    v=nominal; ap,an=authority(v,0)
    coarse_blocks=[(120,np.array(ap['thrusts_N'])),(170,np.array(an['thrusts_N'])),(150,np.zeros(5))]
    coarse_rows,coarse=simulate(v,0,coarse_blocks,[.03,.05],A['drag_cases'][1],.001,initial=hover(v))
    fine_rows,fine=simulate(v,0,[(n*2,u) for n,u in coarse_blocks],[.03,.05],A['drag_cases'][1],.0005,initial=hover(v))
    write_csv(out/'convergence_dt_1ms.csv',coarse_rows); write_csv(out/'convergence_dt_0p5ms.csv',fine_rows)
    checks['same_commands_dt_halving_state_max_abs']=float(np.max(np.abs(np.array(coarse['final_state'])-fine['final_state'])))
    checks['inverted_feasible_count']=sum(x['feasible'] for x in inverted)
    checks['passed']=bool(checks['freefall_z_error_m']<1e-10 and checks['hover_wrench_error']<1e-10
        and checks['baseline_pitch_acceleration_formula_error']<1e-10 and checks['all_lp_constraints_max_residual']<1e-8
        and checks['same_commands_dt_halving_state_max_abs']<1e-5)
    write_json(out/'checks.json',checks)
    details={}
    for name,v in [('nominal',nominal),('light_probe',light)]:
        hu=hover(v); det=dict(vehicle=asdict(v),cg_m=v.cg.tolist(),I_kgm2=v.I.tolist(),
            Iyy_ratio=float(v.I[1,1]/I0[1,1]),hover_thrusts_N=hu.tolist(),hover_shaft_proxy_W=shaft_power(hu,v),
            alpha0_authority=authority(v,0),alpha180_authority=authority(v,180))
        details[name]=det
    write_json(out/'candidate_details.json',details)
    power=[]
    for kappa in A['reaction_ratio_sensitivity_m']:
      v=Vehicle(**A['light_probe'],reaction_ratio_m=kappa)
      ap,an=authority(v,0)
      for ratio in A['aux_kT_ratio_sensitivity']:
       for direction,r in zip(['positive','negative'],[ap,an]):
        p=shaft_power(np.array(r['thrusts_N']),v,ratio)
        power.append(dict(kappa_m=kappa,kT_ratio=ratio,direction=direction,accel_rad_s2=r['pitch_accel_rad_s2'],
          shaft_proxy_W=p,electric_proxy_low_W=p/.9,electric_proxy_high_W=p/.7+15))
    write_csv(out/'power_sensitivity.csv',power)
    write_csv(out/'tilt_time_bounds.csv',[dict(rate_deg_s=r,turn90_s=90/r,turn180_s=180/r)
                 for r in A['tilt_speed_sensitivity_deg_s']])
    if not checks['passed']: raise RuntimeError('Required physics verification failed; see checks.json')
    return dict(checks=checks,scan_count=len(scan),inverted_cases=len(inverted),dynamic_cases=len(summary),
                dynamic_passes=sum(s.get('success',False) for s in summary))

if __name__=='__main__':
    stamp=datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
    out=ROOT/'runs'/stamp; out.mkdir(parents=True,exist_ok=False)
    meta=dict(start_local=stamp,status='running',python=sys.version,numpy=np.__version__,scipy=scipy.__version__,
              config=C,source_manifest=json.loads((ROOT/'sources/manifest.json').read_text(encoding='utf-8-sig')))
    for p in [Path(__file__),ROOT/'configs/stage1.json']:
        meta[p.name+'_sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
        (out/p.name).write_bytes(p.read_bytes())
    write_json(out/'run.json',meta)
    try:
        result=run(out); meta.update(status='completed',result=result)
    except Exception:
        meta['status']='failed'; (out/'error.txt').write_text(traceback.format_exc(),encoding='utf-8'); raise
    finally:
        write_json(out/'run.json',meta)
        print(str(out),flush=True)
    print(json.dumps(result,indent=2))
