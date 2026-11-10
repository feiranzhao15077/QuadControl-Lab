"""Evidence register and figures; reads completed run, never simulates flight."""
from pathlib import Path
import json,csv,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[1]
RUN=R/'runs/20261110_141149_parameter_review'
SOURCE=R/'sources/parameter_review_20261110'
OUT=R/'figures';OUT.mkdir(exist_ok=True)
def read(p):return list(csv.DictReader(p.open(encoding='utf-8')))
config=json.loads((R/'configs/parameter_review.json').read_text())
rows=read(RUN/'envelope.csv');caps=read(RUN/'power_cap_sensitivity.csv')
register=[]
def fact(key,value,unit,status,source,locator,note=''):
 register.append(dict(parameter=key,value=value,unit=unit,evidence_status=status,source=source,locator=locator,note=note))
fact('motor_2004_mass',16.4,'g','manufacturer_spec','emax2004.html / emax2004_0.jpg','3000KV specifications','excluding silicone wires')
fact('motor_1404_mass',8.6,'g','manufacturer_spec','emax1404.html','specifications','no verified thrust curve; excluded from thrust-qualified combinations')
for tail in json.loads((RUN/'curve_interpolations.json').read_text()):
 for key in ['power_W','rpm','current_A']:
  fact('tail_'+str(tail['tail_N'])+'N_'+key,tail[key],key,'derived_interpolation_of_factory_table','emax2004_5.jpg','3000KV / AVAN5120 /16V','static test; not independent measurement; no dynamic bandwidth')
for key,val,unit,note in [('servo_mass',6,'g','+/-10%'),('servo_default_travel',120,'deg','cannot directly cover180deg'),
 ('servo_no_load_speed_6V',.08,'s/60deg','no load'),('servo_rated_speed_6V',.2,'s/60deg','rated condition'),
 ('servo_rated_torque_6V',.04,'N m','not stall torque'),('servo_rated_current_6V',.22,'A',''),('servo_stall_current_6V',.58,'A','')]:
 fact(key,val,unit,'manufacturer_spec','kst_x06.html','X06 specification table',note)
fact('esc_mass',6.8,'g','manufacturer_spec','hobbywing.pdf','04 Specifications /30A','not4in1; no BEC')
fact('esc_continuous_current',30,'A','manufacturer_spec','hobbywing.pdf','04 Specifications /30A','2-4S')
fact('foldable_aircraft_takeoff_mass',580,'g','paper_reported','foldable2018.pdf','IV-A Experimental platform','not the user aircraft')
fact('foldable_morphing_hardware_mass',65,'g','paper_reported','foldable2018.pdf','IV-A Experimental platform','four arms mechanics+electronics; do not divide into a tail design')
fact('foldable_servo_range',170,'deg','paper_reported','foldable2018.pdf','IV-A Experimental platform','about170deg')
fact('imamura_ET_aircraft_net_weight',2.59,'kg','paper_reported','imamura2016.pdf','Table2','whole prototype, not incremental hardware mass; encryptedPDF preflight unavailable; table visually checked')
fact('imamura_ducted_fan_thrust',1.1,'kgf','paper_reported','imamura2016.pdf','Table4','68mm impeller, operating conditions incomplete; do not transplant')
fact('porter_mass',2.168,'kg','paper_reported','porter2016.pdf','Table2','four rotors, one tilting')
fact('porter_kT_as_printed',4.389e-7,'N s2','paper_internal_consistency_flag','porter2016.pdf','Table2 + equation9','as printed Tmax1.391N is below21.260N weight; do not import')
for kind in ['ground_locked','inflight_active']:
 for budget in ['low','nominal','high']:
  rr=next(x for x in rows if x['kind']==kind and x['budget']==budget and float(x['length_m'])==.2)
  fact(kind+'_mass_'+budget,float(rr['added_mass_g']),'g','mixed_specs_plus_research_budget','configs/parameter_review.json','components at0.2m','not weighed hardware; no confidence interval')
for key in ['prop','tilt_pivot_bracket','servo_supply','fold_hinge_lock','extension_slide_lock','wire_connectors','tube_at_0p2m','active_extra_actuators']:
 fact(key+'_mass_budget',json.dumps(config['assumptions']['components_mass_g_low_nominal_high'][key]),'g low/nominal/high','research_assumption','configs/parameter_review.json','mass budget','not confirmed design or supplier spec')
for key in ['main_rotor_battery_voltage','battery_peak_current','tail_thrust_step_response','rotating_rotor_inertia','loaded180deg_tilt_time','telescoping_mechanism_strength']:
 fact(key,'unknown','','not_available','','','requires source data or measurement')
with (R/'docs/parameter_register.csv').open('w',newline='',encoding='utf-8') as f:
 w=csv.DictWriter(f,fieldnames=list(register[0]));w.writeheader();w.writerows(register)
with plt.rc_context({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42}):
 fig,axs=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
 curve=config['curve_rows'];g=9.80665
 axs[0].plot([x['thrust_gf']*g/1000 for x in curve],[x['power_W'] for x in curve],'o-',color='#0072B2',label='Manufacturer static table')
 inter=json.loads((RUN/'curve_interpolations.json').read_text())
 axs[0].scatter([x['tail_N'] for x in inter],[x['power_W'] for x in inter],marker='x',s=60,color='#A33D00',label='Interpolated4N/8N')
 axs[0].set(xlabel='Auxiliary thrust (N)',ylabel='Auxiliary electrical input (W)',title='A  2004 motor + AVAN5120, 16V',ylim=(0,550));axs[0].legend(fontsize=8)
 for kind,color,mark,style in [('ground_locked','#0072B2','o','-'),('inflight_active','#A33D00','s','--')]:
  for cap,alpha in [(4,.6),(8,1.)]:
   rr=[x for x in rows if x['kind']==kind and x['budget']=='nominal' and float(x['kappa_m'])==.014 and int(x['alpha_deg'])==180 and float(x['tail_cap_N'])==cap]
   axs[1].plot([float(x['length_m']) for x in rr],[100*(1-float(x['time_ratio'])) for x in rr],color=color,marker=mark,ls=style,alpha=alpha,
    label=('Ground locked' if kind=='ground_locked' else 'Inflight active')+f' /{cap}N')
 axs[1].axhline(0,color='#555555',lw=1);axs[1].set(xlabel='Tail axis distance from original center (m)',ylabel='Ideal flip-time reduction vs baseline (%)',title='B  Conditional budget; no power cap');axs[1].legend(fontsize=8)
 for name,color,mark in [('baseline','#555555','^'),('ground_locked_nominal','#0072B2','o'),('inflight_active_nominal','#A33D00','s')]:
  rr=[x for x in caps if x['name']==name]
  axs[2].plot([float(x['power_cap_W']) for x in rr],[1000*float(x['ideal_flip_s']) for x in rr],marker=mark,ls='--',color=color,label=name.replace('_nominal','').replace('_',' '))
 axs[2].set(xlabel='Assumed common electrical ceiling (W)',ylabel='Conditional ideal flip time (ms)',title='C  Fixed body Fz=weight; sampled search');axs[2].legend(fontsize=8)
 for ax in axs:ax.grid(alpha=.2)
 fig.suptitle('Parameter review: manufacturer data and conditional calculations',fontsize=13)
 fig.savefig(OUT/'parameter_review.png',dpi=170);fig.savefig(OUT/'parameter_review.pdf');plt.close(fig)
manifest={str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in SOURCE.rglob('*') if p.is_file()}
(SOURCE/'final_archive_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(OUT/'parameter_review_manifest.json').write_text(json.dumps({'source_run':str(RUN),'code_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
 'evidence':'manufacturer static data plus conditional calculations; no new flight time integration',
 'transformations':['gf to N; second to millisecond; ratios to stage1 baseline; piecewise linear curve interpolation; no extrapolation'],
 'limits':'mass ranges are budgets; power curve starts at3.707N; cap search sampled not global; dashed lines connect sampled cases only'},indent=2),encoding='utf-8')
print(R/'docs/parameter_register.csv');print(OUT/'parameter_review.png')
