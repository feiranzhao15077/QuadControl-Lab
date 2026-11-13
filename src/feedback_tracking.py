"""Finite-time local TVLQR tracker around archived physical trajectories."""
import os
for name in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:
    os.environ[name]='1'
import casadi as ca
import numpy as np
from offline_pitch_model import ROOT, Case, read


def qmul(a,b):
    return ca.vertcat(a[0]*b[0]-ca.dot(a[1:],b[1:]),a[0]*b[1:]+b[0]*a[1:]+ca.cross(a[1:],b[1:]))


def local_error(x,ref):
    """Quaternion-sign invariant local error; rate components use body coordinates."""
    q=x[6:10]/np.linalg.norm(x[6:10]);r=ref[6:10]/np.linalg.norm(ref[6:10])
    scalar=float(r@q)
    vector=r[0]*q[1:]-q[0]*r[1:]-np.cross(r[1:],q[1:])
    return np.r_[x[:6]-ref[:6],2*(1 if scalar>=0 else -1)*vector,x[10:]-ref[10:]]


def error_symbolic(x,ref):
    q=x[6:10]/ca.norm_2(x[6:10]);r=ref[6:10]/ca.norm_2(ref[6:10])
    d=qmul(ca.vertcat(r[0],-r[1:]),q)
    return ca.vertcat(x[:6]-ref[:6],2*ca.if_else(d[0]>=0,1,-1)*d[1:],x[10:]-ref[10:])


def predicted_power(case,old,u):
    """Ten fixed1ms intervals; independent of the actual plant step size."""
    p=case.aux;n=case.nr;dt=.001
    starts=np.arange(10)[:,None]*dt
    w0=u+(old-u)*np.exp(-starts/p.taus[:n])
    wm=u+(old-u)*np.exp(-(starts+.5*dt)/p.taus[:n])
    w1=u+(old-u)*np.exp(-(starts+dt)/p.taus[:n])
    shaft=p.kq[:n]*wm**3+.5*p.J[:n]*(w1*w1-w0*w0)/dt
    return (np.maximum(shaft,0)/p.eta[:n]).sum(axis=1)


class Tracker:
    def __init__(self,vehicle, gain_file=None):
        self.case=Case(vehicle);self.plan=read(ROOT/'configs/feedback_tracking_plan.json')
        self.folder=ROOT/'runs'/self.plan['references'][vehicle]/'replay'
        self.x=np.load(self.folder/'control_states.npz')['states'][:,:self.case.nx]
        self.u=np.load(self.folder/'commands.npz')['driver_radps']
        s=self.plan['error_scale'];self.scale=np.r_[np.full(3,s['position_m']),np.full(3,s['velocity_mps']),np.full(3,s['attitude_rad']),np.full(3,s['body_rate_radps']),np.full(self.case.nr,s['rotor_speed_radps'])]
        self.ne=len(self.scale);self.rows=[]
        if gain_file is not None:
            self.K=np.load(gain_file)['K']
        else:
            self.linear=self.build_linearization()

    def build_linearization(self):
        c=self.case
        ref=ca.MX.sym('ref',c.nx);unom=ca.MX.sym('unom',c.nr);nextref=ca.MX.sym('nextref',c.nx)
        z=ca.MX.sym('z',self.ne);du=ca.MX.sym('du',c.nr)
        e=ca.DM(self.scale)*z
        dq=ca.vertcat(1,.5*e[6:9]);dq/=ca.norm_2(dq)
        x=ca.vertcat(ref[:6]+e[:6],qmul(ref[6:10],dq),ref[10:]+e[9:])
        y=c.f10(x,unom+self.plan['driver_scale_radps']*du)[0]
        err=error_symbolic(y,nextref)/ca.DM(self.scale)
        return ca.Function('local_dynamics',[ref,unom,nextref,z,du],[err,ca.jacobian(err,z),ca.jacobian(err,du)])

    def build_gains(self):
        n=len(self.u);nr=self.case.nr
        e,a,b=self.linear.map(n,'serial')(self.x[:-1].T,self.u[:,:nr].T,self.x[1:].T,np.zeros((self.ne,n)),np.zeros((nr,n)))
        aa=np.asarray(a).reshape(self.ne,n,self.ne).transpose(1,0,2)
        bb=np.asarray(b).reshape(self.ne,n,nr).transpose(1,0,2)
        cfg=self.plan['cost']
        Q=np.diag([cfg['body_error_diagonal']]*12+[cfg['motor_error_diagonal']]*nr)
        R=np.eye(nr)*cfg['input_diagonal'];P=cfg['terminal_multiplier']*Q
        K=np.empty((n,nr,self.ne));minimum=float(np.linalg.eigvalsh(P).min());stationarity=0.
        for k in range(n-1,-1,-1):
            A,B=aa[k],bb[k]
            S=R+B.T@P@B;np.linalg.cholesky(S)
            K[k]=np.linalg.solve(S,B.T@P@A)
            stationarity=max(stationarity,float(np.abs(S@K[k]-B.T@P@A).max()))
            closed=A-B@K[k]
            P=Q+K[k].T@R@K[k]+closed.T@P@closed
            P=(P+P.T)*.5
            minimum=min(minimum,float(np.linalg.eigvalsh(P).min()))
        self.K=K
        assert np.isfinite(K).all() and minimum>0
        return dict(max_scaled_reference_defect=float(np.abs(np.asarray(e)).max()),minimum_riccati_eigenvalue=minimum,max_stationarity_residual=stationarity)

    def __call__(self,k,state,feedforward):
        c=self.case;p=self.plan;u=feedforward[:c.nr].copy()
        e=local_error(state[:c.nx],self.x[k])/self.scale
        correction=np.zeros(c.nr);box=False;factor=1.;correction_clip=False
        if k*.01>=p['feedback_start_s']-1e-10 and np.linalg.norm(e)>=p['zero_error_deadband_scaled']:
            raw=-p['driver_scale_radps']*(self.K[k]@e)
            correction=np.clip(raw,-p['max_correction_radps'],p['max_correction_radps'])
            correction_clip=bool(np.any(correction!=raw))
            target=u+correction
            u=np.clip(target,0,c.aux.wmax[:c.nr]);box=bool(np.any(u!=target))
            def allowed(candidate):
                return bool(np.sum(c.aux.kt[:4]*candidate[:4]**2)<=20-1e-6 and predicted_power(c,state[13:13+c.nr],candidate).max()<=299.)
            if not allowed(u):
                assert allowed(np.zeros(c.nr)), 'zero-driver predictive anchor infeasible'
                low,high=0.,1.
                for _ in range(40):
                    middle=(low+high)*.5
                    if allowed(middle*u):low=middle
                    else:high=middle
                factor=low;u*=factor
        result=np.zeros(5);result[:c.nr]=u
        self.rows.append(dict(time_s=k*.01,scaled_error_norm=float(np.linalg.norm(e)),
            max_actual_correction_radps=float(np.max(np.abs(u-feedforward[:c.nr]))),
            correction_limited=correction_clip,motor_box_limited=box,predictive_scale=factor))
        return result
