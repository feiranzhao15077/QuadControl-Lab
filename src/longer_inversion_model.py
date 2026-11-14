"""Duration-aware whole-flight joint transcription; original plant remains authoritative."""
from copy import deepcopy
import casadi as ca
import numpy as np

from offline_pitch_model import ROOT, REPO, Case, read, write, ParamLoader, vehicle_factory, MidpointPlant, phase_reference

PLAN = read(ROOT / 'configs/longer_inversion_plan.json')


class FullCase(Case):
    def __init__(self, vehicle, batch='runs/longer_inversion_base_v1', source_vehicle=None):
        self.vehicle, self.plan = vehicle, deepcopy(PLAN)
        dataset = ROOT / batch
        protocol = read(dataset / 'protocol.json')
        case = next(c for c in protocol['cases'] if c['vehicle'] == vehicle)
        self.cfg = deepcopy(protocol['baseline_protocol'] | case)
        physical = deepcopy(protocol['physical'])
        physical['main_lag_s'] = self.cfg['motor_lag_s']
        physical['tail_cap_N'] = 4. if vehicle == 'C' else 0.
        self.cfg['physical'] = physical
        self.params, self.cg, self.positions, self.meta = vehicle_factory(
            ParamLoader().load(dataset / 'quad_params.yaml'), protocol, case, physical)
        self.aux = MidpointPlant(self.params, self.cg, self.positions, deepcopy(physical))
        self.nr = 5 if vehicle == 'C' else 4
        self.nx = 13 + self.nr
        source_vehicle = source_vehicle or ('B' if vehicle == 'C' else vehicle)
        source = next(c for c in protocol['cases'] if c['vehicle'] == source_vehicle)
        folder = dataset / source['id']
        a = np.load(folder / 'physics.npz')['samples']
        m = np.load(folder / 'midpoint_physics.npz')['samples']
        s = read(folder / 'summary.json')
        assert s['abort_reason'] is None, 'Incomplete flight cannot seed the full joint horizon'
        states = np.c_[a[:, 1:14], m[:, 1:6]]
        states = np.vstack([states[::10], np.r_[s['final_state'], m[-1, 11:16]]])
        commands = m[::10, 16:21].copy()
        assert np.max(np.abs(m[:, 16:21]-np.repeat(commands, 10, axis=0))) < 1e-10
        self.warm = dict(folder=folder, states=states, commands=commands, summary=s)
        self.xwarm, self.uwarm = states[:, :self.nx].copy(), commands[:, :self.nr].copy()
        self.scale = np.r_[np.full(6, 10.), np.ones(4), np.full(3, 10.), np.full(self.nr, 1000.)]
        self.begin = round(self.plan['decision_start_s']/.01)
        self.times = np.arange(len(commands)+1)*.01
        assert abs(self.times[-1]-self.cfg['duration_s']) < 1e-9
        self.refs = [phase_reference(float(t), self.cfg) for t in self.times]
        self.f1 = self.make_step(.001)
        self.f10 = self.make_full_interval()
        self.err = self.make_error()

    def make_full_interval(self):
        x, u = ca.MX.sym('x', self.nx), ca.MX.sym('u', self.nr)
        y, pp, states, signed = x, [], [], []
        p, n = self.aux, self.nr
        for k in range(10):
            y, power = self.f1(y, u)
            pp.append(power); states.append(y)
            old = u+(x[13:]-u)*ca.DM(np.exp(-k*.001/p.taus[:n]))
            mid = u+(x[13:]-u)*ca.DM(np.exp(-(k+.5)*.001/p.taus[:n]))
            end = u+(x[13:]-u)*ca.DM(np.exp(-(k+1)*.001/p.taus[:n]))
            signed.append((ca.DM(p.kq[:n])*mid**3+.5*ca.DM(p.J[:n])*(end**2-old**2)/.001)/ca.DM(p.eta[:n]))
        powers, dense = ca.vertcat(*pp), ca.horzcat(*states)
        return ca.Function('whole_flight_interval', [x, u],
                           [y, powers, dense[2, :], .001*ca.sum1(powers), dense, ca.horzcat(*signed)])

    def build_problem(self, seed=0):
        n = len(self.uwarm)-self.begin
        opt = ca.Opti()
        xs, us = opt.variable(self.nx, n+1), opt.variable(self.nr, n)
        peak, rho = opt.variable(self.nr, n), opt.variable()
        X = ca.repmat(ca.DM(self.scale), 1, n+1)*xs
        U = 1000*us
        nxt, _, heights, _, dense, raw = self.f10.map(n, 'serial')(X[:, :-1], U)
        defects = (X[:, 1:]-nxt)/ca.repmat(ca.DM(self.scale), 1, n)
        opt.subject_to(defects == 0)
        opt.subject_to(xs[:, 0] == self.xwarm[self.begin]/self.scale)
        upper = self.aux.wmax[:self.nr]/1000
        opt.subject_to(opt.bounded(0, us, ca.repmat(ca.DM(upper), 1, n)))
        opt.subject_to(opt.bounded(0, xs[13:, :], ca.repmat(ca.DM(upper), 1, n+1)))
        opt.subject_to(ca.vec(peak) >= 0)
        opt.subject_to(ca.vec(ca.kron(peak, ca.DM.ones(1, 10))-raw/100) >= 0)
        opt.subject_to(ca.sum1(peak) <= 2.995)
        opt.subject_to(ca.DM(self.aux.kt[:4]).T @ (U[:4, :]**2) <= 20-1e-6)
        opt.subject_to(ca.vec(heights) >= 3.01)
        i = round(2.5/.01)-self.begin
        target = self.xwarm[round(2.5/.01)]
        opt.subject_to(ca.sumsqr(X[:3, i]-target[:3])/.02**2 <= 1)
        opt.subject_to(ca.sumsqr(X[3:6, i]-target[3:6])/.02**2 <= 1)
        opt.subject_to(ca.sumsqr(X[10:13, i]-target[10:13])/.02**2 <= 1)
        q = X[6:10, i]/ca.norm_2(X[6:10, i])
        qt = target[6:10]/np.linalg.norm(target[6:10])
        opt.subject_to((1-ca.dot(q, qt)**2)/np.sin(np.deg2rad(.5/2))**2 <= 1)
        hard_count = opt.ng
        tt = (np.arange(n*10)+1)*.001+self.times[self.begin]
        rr = np.array([[r[1], r[2]] for r in [phase_reference(float(t), self.cfg) for t in tt]]).T
        errors = self.err.map(n*10, 'serial')(dense, rr)
        action_end = 2.5+sum(s['duration_s'] for s in self.cfg['motion']['segments'])
        inv_end = 3.15+self.cfg['inverted_dwell_s']
        active = np.flatnonzero((tt >= 2.5-1e-9) & (tt <= action_end+1e-9)).tolist()
        inverted = np.flatnonzero((tt >= 3.15-1e-9) & (tt <= inv_end+1e-9)).tolist()
        final = np.flatnonzero(tt >= self.cfg['duration_s']-1-1e-9).tolist()
        task = ca.vertcat(
            ca.vec(errors[0, active]/np.sin(np.deg2rad(9.9/2))**2-1),
            ca.vec(errors[1, active]/1.49**2-1),
            ca.vec(errors[0, inverted]/np.sin(np.deg2rad(7.9/2))**2-1),
            ca.vec(errors[2, inverted]/.99**2-1),
            ca.vec(errors[3, final]/.49**2-1),
            ca.vec(errors[4, final]/.24**2-1),
            ca.vec(errors[5, final]/np.sin(np.deg2rad(2.9/2))**2-1),
            ca.vec(errors[2, final]/.19**2-1))
        opt.subject_to(task <= rho)
        opt.subject_to(rho >= 0)
        departure = ca.sumsqr(us-ca.DM(self.uwarm[self.begin:].T/1000))/us.numel()
        objective = rho+1e-7*departure
        opt.minimize(objective)
        xx, uu = self.xwarm[self.begin:].copy(), self.uwarm[self.begin:].copy()
        if seed:
            rel = self.times[self.begin:-1]-self.times[self.begin]
            wave = np.where(rel <= 1.9, np.sin(np.pi*np.minimum(rel, 1.9)/1.9)**2, 0.)
            uu[:, :4] += wave[:, None]*.005*self.aux.wmax[:4]*np.array([1, -1, 1, -1])
            if self.nr == 5:
                uu[:, 4] = wave*.1*self.aux.wmax[4]
            uu = np.clip(uu, 0, self.aux.wmax[:self.nr])
            for j, u in enumerate(uu):
                xx[j+1, 13:] = u+(xx[j, 13:]-u)*np.exp(-.01/self.aux.taus[:self.nr])
        initial_raw = np.asarray(self.f10.map(n, 'serial')(xx[:-1].T, uu.T)[5])
        initial_peaks = np.maximum(initial_raw.reshape(self.nr, n, 10).max(axis=2), 0)/100+1e-8
        opt.set_initial(xs, xx.T/self.scale[:, None])
        opt.set_initial(us, uu.T/1000)
        opt.set_initial(peak, initial_peaks)
        opt.set_initial(rho, 0.)
        task0 = np.asarray(opt.debug.value(task, opt.initial())).ravel()
        opt.set_initial(rho, max(0., task0.max())+.01)
        return dict(opt=opt, X=X, U=U, peak=peak, rho=rho, objective=objective,
                    departure=departure, defects=defects, task=task, hard_count=hard_count,
                    time_s=self.times[self.begin:], dense_times=tt)
