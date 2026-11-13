"""Smooth signed electrical ledgers; original positive-part physics unchanged."""
import casadi as ca
import numpy as np


def signed_ledger(case):
    n=case.nr;p=case.aux
    old=ca.MX.sym('old',n);u=ca.MX.sym('driver',n);outputs=[]
    for dt,count in [(.001,10),(.0005,20)]:
        rows=[]
        for i in range(count):
            start=u+(old-u)*ca.DM(np.exp(-i*dt/p.taus[:n]))
            mid=u+(old-u)*ca.DM(np.exp(-(i+.5)*dt/p.taus[:n]))
            end=u+(old-u)*ca.DM(np.exp(-(i+1)*dt/p.taus[:n]))
            rows.append((ca.DM(p.kq[:n])*mid**3+.5*ca.DM(p.J[:n])*(end**2-start**2)/dt)/ca.DM(p.eta[:n]))
        outputs.append(ca.horzcat(*rows))
    return ca.Function('signed_electrical_ledger',[old,u],outputs)


def compress_brake(commands,old_T=.03,new_T=.02):
    """Average old held speeds over mapped new intervals, preserving prep/hold."""
    old_count=round(old_T/.01);new_count=round(new_T/.01)
    assert commands.shape[0]==50+old_count
    out=[]
    for k in range(new_count):
        start=k*old_count/new_count;end=(k+1)*old_count/new_count
        weights=np.maximum(0,np.minimum(np.arange(old_count)+1,end)-np.maximum(np.arange(old_count),start))/(end-start)
        assert abs(weights.sum()-1)<1e-12
        out.append(weights@commands[30:30+old_count])
    return np.vstack([commands[:30],out,commands[30+old_count:]])
