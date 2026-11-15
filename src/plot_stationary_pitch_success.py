"""Nominal successful-tail detail; all failure traces remain in the overview."""
import hashlib
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from analyze_stationary_pitch import ROOT,read,write,trace,load_plan,archive

def main():
    out=ROOT/'runs/stationary_pitch_detail_v1'; out.mkdir(exist_ok=False)
    archive(out,load_plan())
    fig,axes=plt.subplots(1,2,figsize=(11,4.3),layout='constrained')
    files=[]
    for name,color,style in [('C','#009E73','-'),('C_current','#E69F00','--')]:
        path=ROOT/'runs/stationary_pitch_v2'/(name+'_1ms')
        summary,(t,x,pitch,ref,attitude,error)=trace(path)
        assert summary['task_passed']
        axes[0].plot(t,error*100,color=color,ls=style,label=name)
        mask=(t>=2)&(t<=9)
        axes[1].plot(t[mask],attitude[mask],color=color,ls=style,label=name)
        files.extend([path/'trajectory.npz',path/'summary.json',path/'case_plan.json'])
    for ax,title,unit in zip(axes,['Position hold: nominal active tail','Full attitude tracking error'],['Error (cm)','Error (deg)']):
        ax.set(title=title,xlabel='Python simulation time (s)',ylabel=unit,xlim=(0,12))
        ax.grid(alpha=.2); ax.axvspan(2,9,color='#0072B2',alpha=.04); ax.legend()
    fig.suptitle('Successful-case detail from saved1ms simulation data\nA/B/L and slow-C failures are retained in the full overview',fontsize=12)
    figures=['stationary_pitch_success.png','stationary_pitch_success.pdf']
    fig.savefig(ROOT/'figures'/figures[0],dpi=160); fig.savefig(ROOT/'figures'/figures[1]); plt.close(fig)
    write(out/'manifest.json',dict(status='completed',new_physical_flights=0,
        data_hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        figure_hashes={f:hashlib.sha256((ROOT/'figures'/f).read_bytes()).hexdigest() for f in figures}))

if __name__=='__main__': main()
