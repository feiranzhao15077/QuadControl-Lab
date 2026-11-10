"""Figures from archived CSVs only. No simulated trajectories are generated here."""
from pathlib import Path
import json,csv,sys,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
P=ROOT/'runs/20261110_123637'
E=ROOT/'runs/20261110_123938_extension'
OUT=ROOT/'figures'; OUT.mkdir(exist_ok=True)
def read(p):
    return list(csv.DictReader(p.open(encoding='utf-8')))
def col(rows,k):return np.array([float(r[k]) for r in rows])

colors=['#0072B2','#D55E00','#009E73','#6A3D9A']
with plt.rc_context({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'savefig.facecolor':'white','pdf.fonttype':42}):
    fig,axs=plt.subplots(2,2,figsize=(12,8.3),layout='constrained')
    ax=axs[0,0]; rows=read(E/'ideal_flip_scan.csv')
    for j,(length,thrust) in enumerate([(.2,4),(.2,8),(.3,4),(.35,4)]):
        r=[x for x in rows if x['alpha_deg']=='180' and float(x['tail_length_m'])==length and float(x['tail_max_N'])==thrust]
        ax.plot(1000*col(r,'added_mass_kg'),col(r,'time_ratio'),marker=['o','s','^','D'][j],
                ls=['-','--','-.',':'][j],color=colors[j],label=f'l={length:g} m, tail max={thrust:g} N')
    ax.axhline(1,color='#555555',lw=1); ax.set(xlabel='Added assembly mass (g)',ylabel='Ideal flip time / baseline',
         title='A  Mass can erase the braking benefit',ylim=(.8,2.1))
    ax.legend(fontsize=8,loc='upper left'); ax.grid(alpha=.2)
    ax=axs[0,1]
    paths=[(P/'flip_baseline_lag0.00_disabled.csv','Base quad',0),
           (P/'flip_nominal_lag0.00_disabled.csv','150 g, 0.35 m, tilt 0 deg',1),
           (E/'flip180_light_probe_lag0.00_disabled.csv','25 g, 0.30 m, tilt 180 deg',2)]
    for path,label,j in paths:
        r=read(path); ax.plot(col(r,'time_s'),col(r,'pitch_phase_deg'),color=colors[j],ls=['-','--','-.'][j],label=label)
    ax.axhline(180,color='#555555',lw=1);ax.set(xlabel='Simulation time (s)',ylabel='Pitch phase (deg)',
        title='B  Open-loop flip, ideal actuators',ylim=(-5,200));ax.legend(fontsize=8);ax.grid(alpha=.2)
    ax=axs[1,0]
    allsum=json.loads((P/'dynamic_summary.json').read_text())+json.loads((E/'dynamic_summary.json').read_text())
    j=0
    for prefix,label in [('flip_baseline','Base'),('flip180_light_probe','25 g tail')]:
      for drag,style in [('disabled','-'),('assumed_drag','--')]:
        r=[x for x in allsum if x['id'].startswith(prefix+'_') and x.get('drag',{}).get('name')==drag]
        ax.plot([x['lag_s'][0]*1000 for x in r],[x['final_error_to_inverted_deg'] for x in r],
            color=colors[j//2],ls=style,marker=['o','s'][j%2],label=label+(' / no drag' if drag=='disabled' else ' / assumed drag'));j+=1
    ax.axhline(5,color='#555555',lw=1,ls=':');ax.set(xlabel='Main thrust lag (ms); auxiliary lag = 0, 50, 100 ms',
        ylabel='Final orientation error (deg)',title='C  Small ideal gain is sensitive to dynamics',ylim=(0,16));ax.legend(fontsize=8);ax.grid(alpha=.2)
    ax=axs[1,1];r=[x for x in read(E/'hover_fixed_tail.csv') if x['name']=='nominal']
    for i in range(4):
        ax.plot(col(r,'tail_N'),col(r,f'T{i}_N'),color=colors[i],ls=['-','--','-.',':'][i],label=['FR','FL','RL','RR'][i])
    bad=[x for x in r if x['feasible']=='False']
    ax.scatter(col(bad,'tail_N'),col(bad,'T3_N'),marker='x',color='black',label='Infeasible (negative thrust)')
    ax.axhline(0,color='#555555',lw=1);ax.set(xlabel='Auxiliary upward thrust (N)',ylabel='Required main rotor thrust (N)',
        title='D  Upright trim: 150 g / 0.35 m assembly');ax.legend(fontsize=8,ncol=2);ax.grid(alpha=.2)
    fig.suptitle('Tail auxiliary rotor: conditional stage-1 calculations and simulations',fontsize=14)
    fig.savefig(OUT/'stage1_results.png',dpi=180)
    fig.savefig(OUT/'stage1_results.pdf')
    plt.close(fig)
files=list(P.glob('*.csv'))+list(E.glob('*.csv'))+[P/'dynamic_summary.json',E/'dynamic_summary.json']
manifest={'evidence_type':'numerical model results; no hardware data; no animation',
 'matplotlib_version':matplotlib.__version__,'size_inches':[12,8.3],'dpi':180,
 'transforms':['time ratio to original quad; kg to g; s to ms; no smoothing or exclusions'],
 'sources':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
 'plot_code_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
(OUT/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(OUT/'stage1_results.png')
