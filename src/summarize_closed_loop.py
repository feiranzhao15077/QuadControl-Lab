"""Analyze retained Python physical trajectories; never synthesize flight data."""
from pathlib import Path
import json,csv,hashlib,zipfile
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
RUNS=ROOT/'runs'
DEV=RUNS/'baseline_closed_loop_dev_v1'
COVER=RUNS/'baseline_closed_loop_coverage_v1'
HALF=RUNS/'baseline_closed_loop_dt_half_v1'
OUT=RUNS/'baseline_closed_loop_analysis_v1';OUT.mkdir(exist_ok=False)
def load(p):return json.loads(p.read_text(encoding='utf-8'))
def csv_rows(p):return list(csv.DictReader(p.open(encoding='utf-8')))
def column(r,k):return np.array([float(x[k]) for x in r])
def quat_distance(a,b):
    dot=np.abs(np.sum(a*b,axis=-1))/(np.linalg.norm(a,axis=-1)*np.linalg.norm(b,axis=-1))
    return np.rad2deg(2*np.arccos(np.clip(dot,0,1)))

paths=[DEV/'hover_check',DEV/'nominal']+[p for p in COVER.iterdir() if p.is_dir()]
summaries=[];checks=[]
for p in paths:
    s=load(p/'summary.json');cfg=load(p/'conditions.json')
    x=np.load(p/'physics.npz',allow_pickle=False)['samples']
    # Keep original archives unchanged; replace old numeric missing-data sentinels in presentation.
    if s['abort_reason']:
        s['final_window_max']={k:None for k in s['final_window_max']}
    if cfg.get('hover_only'):
        s['inversion_max_error_deg']=None;s['inversion_max_rate_radps']=None
    s['max_altitude_loss_m']=max(0.,cfg['initial_altitude_m']-min(float(x[:,3].min()),s['final_state'][2]))
    s['source_case']=str(p.relative_to(ROOT));summaries.append(s)
    kT=9.80665e-6
    checks.append(dict(id=s['id'],finite=bool(np.isfinite(x).all()),
        monotonic_time=bool(np.all(np.diff(x[:,0])>0)),
        max_time_step_error_s=float(np.max(np.abs(np.diff(x[:,0])-cfg['physics_dt_s']))),
        min_actual_rotor_speed=float(x[:,14:18].min()),max_actual_rotor_speed=float(x[:,14:18].max()),
        max_thrust_reconstruction_error_N=float(np.max(np.abs(kT*np.sum(x[:,14:18]**2,axis=1)-x[:,22])))))

coarse=np.load(DEV/'nominal/physics.npz')['samples'];fine=np.load(HALF/'nominal/physics.npz')['samples'][::2]
assert len(coarse)==len(fine)
convergence=dict(max_time_pairing_error_s=float(np.max(np.abs(coarse[:,0]-fine[:,0]))),
    max_position_difference_m=float(np.max(np.linalg.norm(coarse[:,1:4]-fine[:,1:4],axis=1))),
    max_velocity_difference_mps=float(np.max(np.linalg.norm(coarse[:,4:7]-fine[:,4:7],axis=1))),
    max_attitude_difference_deg=float(np.max(quat_distance(coarse[:,7:11],fine[:,7:11]))),
    max_rate_difference_radps=float(np.max(np.linalg.norm(coarse[:,11:14]-fine[:,11:14],axis=1))),
    altitude_loss_difference_m=abs(load(DEV/'nominal/summary.json')['max_altitude_loss_m']-load(HALF/'nominal/summary.json')['max_altitude_loss_m']))
convergence['criteria']=dict(max_position_difference_m=.02,max_velocity_difference_mps=.05,
    max_attitude_difference_deg=.2,max_rate_difference_radps=.1)
convergence['passed']=all(convergence[k]<=v for k,v in convergence['criteria'].items())
checks_ok=all(c['finite'] and c['monotonic_time'] and c['max_time_step_error_s']<1e-9 and
    c['min_actual_rotor_speed']>=0 and c['max_actual_rotor_speed']<=1000.+1e-8 and
    c['max_thrust_reconstruction_error_N']<1e-9 for c in checks)
analysis=dict(cases=summaries,physics_checks=checks,physics_checks_passed=checks_ok,
    step_convergence=convergence,notes=[
        'This is a feasible reference/controller baseline, not a global optimum.',
        'All states are ideal feedback; explicit motor speed lag and optional assumed disturbances.',
        'Old missing-final-window 1e9 sentinels are displayed as null; original files retained.',
        'Ground-event altitude loss includes the stored exact final state.',
        'Convergence diagnostic thresholds set during analysis, not maneuver acceptance criteria.'])
(OUT/'analysis.json').write_text(json.dumps(analysis,indent=2,ensure_ascii=False),encoding='utf-8')
flat=[]
for s in summaries:
    flat.append(dict(id=s['id'],passed=s['passed'],abort=s['abort_reason'],
        max_altitude_loss_m=s['max_altitude_loss_m'],inversion_max_error_deg=s['inversion_max_error_deg'],
        inversion_max_rate_radps=s['inversion_max_rate_radps'],
        final_position_error_m=s['final_window_max']['position_error_m'],
        final_speed_mps=s['final_window_max']['speed_mps'],shaft_energy_proxy_J=s['shaft_energy_proxy_J'],
        failed_checks='|'.join(k for k,v in s['checks'].items() if not v)))
with (OUT/'summary.csv').open('w',newline='',encoding='utf-8') as f:
    w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)

nom=csv_rows(DEV/'nominal/control.csv')
stress=csv_rows(COVER/'fast_rotation_stress/control.csv')
long=csv_rows(COVER/'long_inversion/control.csv')
with plt.rc_context({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42}):
    fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    ax=axs[0,0]
    ax.plot(column(nom,'time_s'),column(nom,'attitude_upright_error_deg'),color='#0072B2',label='Nominal actual')
    theta=np.mod(column(nom,'theta_ref_deg'),360);ref=np.minimum(theta,360-theta)
    # During recovery the position loop may ask for a small nonzero attitude.
    ax.plot(column(nom,'time_s'),ref,'--',color='#555555',label='Scheduled flip reference')
    ax.plot(column(stress,'time_s'),column(stress,'attitude_upright_error_deg'),':',color='#A33D00',label='Fast stress actual / FAIL')
    ax.set(xlim=(2.3,4.3),xlabel='Simulation time (s)',ylabel='Distance to upright (deg)',title='A  Actual orientation through inversion');ax.legend(fontsize=8)
    ax=axs[0,1]
    for rows,label,style,color in [(nom,'Nominal / PASS','-','#0072B2'),(long,'0.5 s inversion / FAIL','--','#A33D00')]:
        ax.plot(column(rows,'time_s'),column(rows,'x2'),ls=style,color=color,label=label)
    ax.axhline(0,color='#555555',lw=1);ax.axhline(8,color='#555555',lw=1,ls=':')
    ax.set(xlabel='Simulation time (s)',ylabel='Altitude (m)',title='B  Real altitude loss and ground event');ax.legend(fontsize=8)
    ax=axs[1,0]
    for i,(color,style) in enumerate(zip(['#0072B2','#A33D00','#009E73','#6A3D9A'],['-','--','-.',':'])):
        ax.plot(column(nom,'time_s'),column(nom,f'rotor{i}_thrust_N'),color=color,ls=style,label=f'Rotor{i}')
    ax.set(xlim=(.9,4.5),xlabel='Simulation time (s)',ylabel='Actual rotor thrust (N)',title='C  Existing motor model and allocator');ax.legend(fontsize=8,ncol=2)
    ax=axs[1,1]
    ax.plot(column(nom,'time_s'),column(nom,'position_error_m'),color='#0072B2',label='Nominal position error')
    ax.axhline(.5,color='#555555',ls='--',label='Final-window limit')
    ax.axvspan(14.95,15.95,color='#999999',alpha=.2,label='Declared final window')
    ax.set(xlabel='Simulation time (s)',ylabel='Distance to initial position (m)',title='D  Closed-loop recovery');ax.legend(fontsize=8)
    for ax in axs.flat:ax.grid(alpha=.2)
    fig.suptitle('Original quadrotor: reused QuadControl physics and controllers',fontsize=14)
    fig.savefig(ROOT/'figures/baseline_closed_loop.png',dpi=170);plt.close(fig)

source_zip=DEV/'source_snapshot.zip'
with zipfile.ZipFile(source_zip) as z: imported=z.namelist()
manifest={'inputs':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                   for case in paths for p in [case/'physics.npz',case/'control.csv',case/'summary.json']},
    'analysis_script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    'reused_python_files_in_source_archive':imported,'output_evidence':'actual Python simulations, no interpolation animation'}
(OUT/'provenance.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(json.dumps({'physics_checks_passed':checks_ok,'convergence':convergence,'case_summary':flat},indent=2))
