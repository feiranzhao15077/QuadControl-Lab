"""Short preparation/braking/hold OCP; original physical equations unchanged."""
import numpy as np
import casadi as ca
from offline_pitch_model import ROOT,Case,read
from core.dynamics import inertia_tensor_body_kgm2


def reference(t,T,g=9.81):
    t=np.asarray(t);theta=np.empty_like(t);rate=np.empty_like(t);acc=np.zeros_like(t)
    pre=t<=.3+1e-12;s=np.clip((t-.3)/T,0,1)
    theta[:]=2*T*(s-s**3+.5*s**4);rate[:]=2*(1-3*s*s+2*s**3)
    active=(t>.3)&(t<.3+T)
    acc[active]=2/T*(-6*s[active]+6*s[active]**2)
    theta[pre]=-.6+2*t[pre];rate[pre]=2
    q=np.c_[np.cos(theta/2),np.zeros(len(t)),np.sin(theta/2),np.zeros(len(t))]
    tp=np.minimum(t,.3);th=-.6+2*tp
    pv=np.zeros((len(t),6))
    pv[:,0]=g*np.cos(-.6)*tp/2-g*(np.sin(th)-np.sin(-.6))/4
    pv[:,2]=8+g*(np.cos(-.6)-np.cos(th))/4-g*np.sin(-.6)*tp/2-.5*g*tp**2
    pv[:,3]=g*(np.cos(-.6)-np.cos(th))/2
    pv[:,5]=g*(np.sin(th)-np.sin(-.6))/2-g*tp
    pv[t>.3,:3]+=pv[t>.3,3:]*(t[t>.3,None]-.3)
    return q,rate,acc,pv


class Problem:
    def __init__(self,v,T):
        self.c=Case(v);self.v=v;self.T=T;self.plan=read(ROOT/'configs/prespin_braking_plan.json')
        self.N=round((.5+T)/.01);self.duration=self.N*.01;self.nr=self.c.nr;self.nx=self.c.nx
        self.initial=self.c.warm['states'][0,:self.nx].copy()
        self.initial[6:10]=[np.cos(-.3),0,np.sin(-.3),0];self.initial[10:13]=[0,2,0]
        self.scale=np.r_[np.full(6,10.),np.ones(4),np.full(3,10.),np.full(self.nr,1000.)]
        x=ca.MX.sym('x',self.nx);u=ca.MX.sym('u',self.nr)
        y=x;dense=[];powers=[]
        for _ in range(10):
            y,p=self.c.f1(y,u);dense.append(y);powers.append(p)
        # Half-step electrical ledger uses the same exact motor solution.
        old=x[13:];half=[];p=self.c.aux
        for i in range(20):
            w0=u+(old-u)*ca.DM(np.exp(-i*.0005/p.taus[:self.nr]))
            mid=u+(old-u)*ca.DM(np.exp(-(i+.5)*.0005/p.taus[:self.nr]))
            end=u+(old-u)*ca.DM(np.exp(-(i+1)*.0005/p.taus[:self.nr]))
            half.append(ca.sum1(ca.fmax(ca.DM(p.kq[:self.nr])*mid**3+.5*ca.DM(p.J[:self.nr])*(end**2-w0**2)/.0005,0)/ca.DM(p.eta[:self.nr])))
        self.interval=ca.Function('prep_interval',[x,u],[y,ca.horzcat(*dense),ca.vertcat(*powers),ca.vertcat(*half)])

    def warm(self,seed,B=None):
        c=self.c;n=self.N;nr=self.nr
        q,r,acc,pv=reference(np.arange(n+1)*.01,self.T,c.params.environment.gravity_mps2)
        xx=np.c_[pv,q,np.c_[np.zeros(n+1),r,np.zeros(n+1)],np.zeros((n+1,nr))]
        xx[0]=self.initial;uu=np.zeros((n,nr));I=inertia_tensor_body_kgm2(c.params)
        M=c.aux.matrix[[2,3,4,5],:4];mg=c.params.body.mass_kg*c.params.environment.gravity_mps2
        if B is not None:
            xx[:,:17]=B[0][:,:17];uu[:,:4]=B[1][:,:4]
        for k in range(n):
            if B is None:
                thrust=np.linalg.solve(M,[mg,0,I[1,1]*acc[k],0])
                uu[k,:4]=np.sqrt(np.maximum(thrust,0)/c.aux.kt[:4])
            if seed and nr==4:uu[k,:4]*=1+.02*np.array([1,-1,1,-1])
            if seed and nr==5:
                factor=1. if k*.01<.3+self.T else max(0.,1-(k*.01-.3-self.T)/.2)
                uu[k,4]=.35*c.aux.wmax[4]*factor
                tail_mid=uu[k,4]+(xx[k,17]-uu[k,4])*np.exp(-.005/c.aux.taus[4])
                correction=np.linalg.solve(M,-c.aux.matrix[[2,3,4,5],4]*c.aux.kt[4]*tail_mid**2)
                uu[k,:4]=np.sqrt(np.maximum(c.aux.kt[:4]*uu[k,:4]**2+correction,0)/c.aux.kt[:4])
            uu[k]=np.clip(uu[k],0,c.aux.wmax[:nr])
            xx[k+1,13:]=uu[k]+(xx[k,13:]-uu[k])*np.exp(-.01/c.aux.taus[:nr])
        return xx,uu

    def build(self,seed,B=None,warm_start=None,power_epigraph=False,omit_initial_motor_bounds=False):
        # Defaults retain the archived formulation. New studies may supply actual
        # replay nodes and an exactly equivalent smooth electrical-power epigraph.
        xx,uu=self.warm(seed,B) if warm_start is None else warm_start
        o=ca.Opti();xs=o.variable(self.nx,self.N+1);us=o.variable(self.nr,self.N)
        X=ca.DM(self.scale)*xs;U=1000*us
        end,dense,power,half=self.interval.map(self.N,'serial')(X[:,:-1],U)
        defect=(X[:,1:]-end)/ca.DM(self.scale)
        o.subject_to(defect==0);o.subject_to(xs[:,0]==self.initial/self.scale)
        upper=self.c.aux.wmax[:self.nr]/1000
        o.subject_to(o.bounded(0,us,ca.repmat(ca.DM(upper),1,self.N)))
        first=1 if omit_initial_motor_bounds else 0
        if omit_initial_motor_bounds:
            assert np.all(self.initial[13:]>=0) and np.all(self.initial[13:]<=self.c.aux.wmax[:self.nr])
        o.subject_to(o.bounded(0,xs[13:,first:],ca.repmat(ca.DM(upper),1,self.N+1-first)))
        self.build_metadata=dict(xs=xs,us=us)
        if power_epigraph:
            from smooth_prespin_model import signed_ledger
            ledger=signed_ledger(self.c)
            raw,rawhalf=ledger.map(self.N,'serial')(X[13:,:-1],U)
            e=o.variable(self.nr,10*self.N);eh=o.variable(self.nr,20*self.N)
            o.subject_to(ca.vec(e)>=0);o.subject_to(ca.vec(e-raw/100)>=0)
            o.subject_to(ca.vec(eh)>=0);o.subject_to(ca.vec(eh-rawhalf/100)>=0)
            o.subject_to(ca.sum1(e)<=2.995);o.subject_to(ca.sum1(eh)<=2.995)
            r,rh=ledger.map(self.N,'serial')(xx[:-1,13:].T,uu.T)
            o.set_initial(e,np.maximum(np.asarray(r)/100,0)+1e-8)
            o.set_initial(eh,np.maximum(np.asarray(rh)/100,0)+1e-8)
            power=100*e
            self.build_metadata.update(e=e,eh=eh,raw=raw,rawhalf=rawhalf)
        else:
            o.subject_to(ca.vec(power)/300<=299.5/300);o.subject_to(ca.vec(half)/300<=299.5/300)
        o.subject_to(ca.DM(self.c.aux.kt[:4]).T@(U[:4,:]**2)/20<=(20-1e-6)/20)
        times=np.arange(1,self.N*10+1)*.001
        q,r,_,pv=reference(times,self.T,self.c.params.environment.gravity_mps2)
        normq=dense[6:10,:]/ca.repmat(ca.sqrt(ca.sum1(dense[6:10,:]**2)),4,1)
        angle=1-ca.sum1(normq*ca.DM(q.T))**2
        pre=np.flatnonzero(times<=.3+1e-10).tolist()
        brake=np.flatnonzero((times>.3+1e-10)&(times<.3+self.T-1e-10)).tolist()
        hold=np.flatnonzero(times>=.3+self.T-1e-10).tolist()
        o.subject_to(ca.sum1((dense[:3,pre]-ca.DM(pv[pre,:3].T))**2)/.004**2<=1)
        o.subject_to(ca.sum1((dense[3:6,pre]-ca.DM(pv[pre,3:].T))**2)/.008**2<=1)
        o.subject_to(angle[:,pre]/np.sin(np.deg2rad(.24)/2)**2<=1)
        o.subject_to(ca.sum1((dense[10:13,pre]-ca.repmat(ca.DM([0,2,0]),1,len(pre)))**2)/.016**2<=1)
        o.subject_to(o.bounded(-.016,dense[11,brake],2.04))
        o.subject_to((dense[10,brake]**2+dense[12,brake]**2)/.04**2<=1)
        o.subject_to(ca.sum1(dense[10:13,hold]**2)/.04**2<=1)
        o.subject_to(angle[:,hold]/np.sin(.016/2)**2<=1)
        o.subject_to(dense[2,:]>=7.51)
        o.subject_to(dense[0,:]**2+dense[1,:]**2<=.59**2)
        o.subject_to(ca.sum1(dense[3:6,:]**2)<=1.99**2)
        objective=.001*ca.sum1(ca.sum2(power))/100+1e-5*ca.sumsqr(us)/self.N
        o.minimize(objective)
        o.set_initial(xs,xx.T/self.scale[:,None]);o.set_initial(us,uu.T/1000)
        return o,X,U,objective,defect
