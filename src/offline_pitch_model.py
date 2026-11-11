"""Symbolic transcription of archived midpoint plant; no replacement simulation."""
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")
import copy
import json
import sys
from pathlib import Path

import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT / "quadcontrol_worktree"
sys.path.insert(0, str(REPO))
from core.params import ParamLoader
from core.dynamics import inertia_tensor_body_kgm2
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.midpoint_response import MidpointPlant
from experiments.tail_auxiliary.maneuver_baseline import phase_reference

read = lambda p: json.loads(Path(p).read_text(encoding="utf-8"))


def write(p, obj):
    Path(p).write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def archived(vehicle):
    folder = ROOT / f"runs/focused_pitch_middle_v1/focused_pitch_middle_{vehicle}"
    a = np.load(folder / "physics.npz")["samples"]
    m = np.load(folder / "midpoint_physics.npz")["samples"]
    e = np.load(folder / "actuator_physics.npz")["samples"]
    s = read(folder / "summary.json")
    assert len(a) == 15370
    states = np.c_[a[:, 1:14], m[:, 1:6]]
    states = np.vstack([states[::10], np.r_[s["final_state"], m[-1, 11:16]]])
    commands = m[::10, 16:21].copy()
    assert np.max(np.abs(m[:, 16:21] - np.repeat(commands, 10, axis=0))) < 1e-10
    return dict(folder=folder, states=states, commands=commands, energy_J=e[-1, -1], summary=s)


class Case:
    def __init__(self, vehicle):
        self.vehicle = vehicle
        self.plan = read(ROOT / "configs/offline_pitch_plan.json")
        batch = ROOT / self.plan["source_batch"]
        protocol = read(batch / "protocol.json")
        case = next(c for c in protocol["cases"] if c["vehicle"] == vehicle)
        self.cfg = protocol["baseline_protocol"] | case
        physical = copy.deepcopy(protocol["physical"] | case.get("physical", {}))
        physical["main_lag_s"] = self.cfg["motor_lag_s"]
        if vehicle != "C":
            physical["tail_cap_N"] = 0.0
        self.cfg["physical"] = physical
        self.params, self.cg, self.positions, self.meta = vehicle_factory(
            ParamLoader().load(batch / "quad_params.yaml"), protocol, case, physical)
        self.aux = MidpointPlant(self.params, self.cg, self.positions, copy.deepcopy(physical))
        self.nr = 5 if vehicle == "C" else 4
        self.nx = 13 + self.nr
        self.warm = archived("B" if vehicle == "C" else vehicle)
        self.xwarm = self.warm["states"][:, :self.nx].copy()
        self.uwarm = self.warm["commands"][:, :self.nr].copy()
        self.scale = np.r_[np.full(6, 10.), np.ones(4), np.full(3, 10.), np.full(self.nr, 1000.)]
        self.begin = round(self.plan["decision_start_s"] / .01)
        self.times = np.arange(1538) * .01
        self.refs = [phase_reference(float(t), self.cfg) for t in self.times]
        assert not np.any(self.cfg.get("torque_pulse_Nm", [0, 0, 0])), "time-varying pulse not supported in this transcription"
        self.f1 = self.make_step(.001)
        self.f10 = self.make_interval()
        self.err = self.make_error()

    @staticmethod
    def rotation(q):
        q = q / ca.sqrt(ca.dot(q, q))
        v = q[1:4]
        s = ca.skew(v)
        return ca.DM.eye(3) + 2*q[0]*s + 2*ca.mtimes(s, s)

    def make_step(self, dt):
        x, u = ca.SX.sym("x", self.nx), ca.SX.sym("u", self.nr)
        old = x[13:]
        p, n = self.aux, self.nr
        mid = u + (old-u)*ca.DM(np.exp(-.5*dt/p.taus[:n]))
        end = u + (old-u)*ca.DM(np.exp(-dt/p.taus[:n]))
        H = ca.mtimes(ca.DM(p.axes[:n].T), ca.DM(p.J[:n])*mid)
        Hd = ca.mtimes(ca.DM(p.axes[:n].T), ca.DM(p.J[:n])*(end-old)/dt)
        wrench = ca.mtimes(ca.DM(p.matrix[:, :n]), ca.DM(p.kt[:n])*mid**2)
        inertia = ca.DM(inertia_tensor_body_kgm2(self.params))
        invI = ca.inv(inertia)
        mass, gravity = self.params.body.mass_kg, self.params.environment.gravity_mps2
        cda = self.cfg.get("CdA_m2", 0.)
        damp = self.cfg.get("angular_damping_Nm_per_radps", 0.)

        def rhs(y):
            q, w, vel = y[6:10], y[10:13], y[3:6]
            drag = -0.5*1.225*cda*ca.sqrt(ca.dot(vel, vel))*vel if cda else ca.DM.zeros(3)
            force = self.rotation(q) @ wrench[:3] + drag
            qdot = .5*ca.vertcat(-ca.dot(q[1:], w), q[0]*w+ca.cross(q[1:], w))
            torque = wrench[3:] - Hd - ca.cross(w, H) - damp*w
            return ca.vertcat(vel, force/mass-ca.DM([0, 0, gravity]), qdot,
                              invI @ (torque-ca.cross(w, inertia@w)))

        body = x[:13]
        k1 = rhs(body); k2 = rhs(body+.5*dt*k1)
        k3 = rhs(body+.5*dt*k2); k4 = rhs(body+dt*k3)
        body_new = body+dt/6*(k1+2*k2+2*k3+k4)
        body_new[6:10] /= ca.sqrt(ca.dot(body_new[6:10], body_new[6:10]))
        shaft = ca.DM(p.kq[:n])*mid**3+.5*ca.DM(p.J[:n])*(end**2-old**2)/dt
        electrical = ca.fmax(shaft, 0)/ca.DM(p.eta[:n])
        return ca.Function("physical_step", [x, u], [ca.vertcat(body_new, end), ca.sum1(electrical)])

    def make_interval(self):
        x, u = ca.MX.sym("x", self.nx), ca.MX.sym("u", self.nr)
        y, powers, heights = x, [], []
        for _ in range(10):
            y, p = self.f1(y, u)
            powers.append(p); heights.append(y[2])
        pp = ca.vertcat(*powers)
        return ca.Function("control_interval", [x, u], [y, pp, ca.vertcat(*heights), .001*ca.sum1(pp)])

    def make_error(self):
        x = ca.SX.sym("x", self.nx)
        r = ca.SX.sym("r", 2)
        q = x[6:10]/ca.sqrt(ca.dot(x[6:10], x[6:10]))
        qref = ca.vertcat(ca.cos(r[0]/2), 0, ca.sin(r[0]/2), 0)
        rate_error = x[10:13] - self.rotation(q).T @ ca.vertcat(0, r[1], 0)
        return ca.Function("errors", [x, r], [ca.vertcat(
            1-ca.dot(q, qref)**2, ca.dot(rate_error, rate_error),
            ca.dot(x[10:13], x[10:13]),
            ca.sumsqr(x[:3]-ca.DM([0, 0, 8])), ca.sumsqr(x[3:6]), 1-q[0]**2)])

    def build_problem(self, seed):
        n = len(self.uwarm)-self.begin
        opt = ca.Opti()
        xs = opt.variable(self.nx, n+1)
        us = opt.variable(self.nr, n)
        X = ca.repmat(ca.DM(self.scale), 1, n+1)*xs
        U = 1000*us
        nxt, powers, heights, energies = self.f10.map(n, "serial")(X[:, :-1], U)
        defects = (X[:, 1:]-nxt)/ca.repmat(ca.DM(self.scale), 1, n)
        opt.subject_to(defects == 0)
        opt.subject_to(xs[:, 0] == self.xwarm[self.begin]/self.scale)
        upper = self.aux.wmax[:self.nr]/1000
        opt.subject_to(opt.bounded(0, us, ca.repmat(ca.DM(upper), 1, n)))
        opt.subject_to(opt.bounded(0, xs[13:, :], ca.repmat(ca.DM(upper), 1, n+1)))
        opt.subject_to(ca.vec(powers)/300 <= 299.99/300)
        opt.subject_to(ca.vec(heights) >= 3.01)
        opt.subject_to(ca.mtimes(ca.DM(self.aux.kt[:4]).T, U[:4, :]**2) <= 20-1e-6)
        rr = np.array([[r[1], r[2]] for r in self.refs[self.begin:]]).T
        errors = self.err.map(n+1, "serial")(X, rr)
        phases = [r[0] for r in self.refs[self.begin:]]
        active = [i for i, p in enumerate(phases) if p not in ["hover", "boost", "recovery"]]
        tt = self.times[self.begin:]
        holds = []
        start = 2.5
        for s in self.cfg["motion"]["segments"]:
            if s["phase"] == "brake_hold":
                holds += np.flatnonzero((tt >= start+.04-1e-9) & (tt < start+s["duration_s"]-1e-9)).tolist()
            start += s["duration_s"]
        final = np.flatnonzero(tt >= 14.37-1e-9).tolist()
        opt.subject_to(errors[0, active]/np.sin(np.deg2rad(9.9/2))**2 <= 1)
        opt.subject_to(errors[1, active]/1.49**2 <= 1)
        opt.subject_to(errors[2, holds]/.99**2 <= 1)
        opt.subject_to(errors[3, final]/.49**2 <= 1)
        opt.subject_to(errors[4, final]/.24**2 <= 1)
        opt.subject_to(errors[5, final]/np.sin(np.deg2rad(2.9/2))**2 <= 1)
        opt.subject_to(errors[2, final]/.19**2 <= 1)
        i = 250-self.begin
        target = self.xwarm[250]
        opt.subject_to(ca.sumsqr(X[:3, i]-target[:3])/.02**2 <= 1)
        opt.subject_to(ca.sumsqr(X[3:6, i]-target[3:6])/.02**2 <= 1)
        opt.subject_to(ca.sumsqr(X[10:13, i]-target[10:13])/.02**2 <= 1)
        q = X[6:10, i]/ca.norm_2(X[6:10, i])
        qt = target[6:10]/np.linalg.norm(target[6:10])
        opt.subject_to((1-ca.dot(q, qt)**2)/np.sin(np.deg2rad(.5/2))**2 <= 1)
        objective = ca.sum2(errors[1, active])/len(active)/1.5**2
        objective += .1*ca.sum2(errors[0, active])/len(active)/np.sin(np.deg2rad(5))**2
        objective += 1e-4*ca.sumsqr(us)/us.numel()
        objective += 1e-4*ca.sum2(energies)/2000
        objective += 1e-4*ca.sumsqr(xs[:13, :]-self.xwarm[self.begin:, :13].T/self.scale[:13, None])/(13*(n+1))
        opt.minimize(objective)
        xx = self.xwarm[self.begin:].copy()
        uu = self.uwarm[self.begin:].copy()
        if seed:
            rel = tt[:-1]-2.2
            wave = np.where(rel <= .7, np.sin(np.pi*np.minimum(rel, .7)/.7)**2, 0.)
            uu[:, :4] += wave[:, None]*.005*self.aux.wmax[:4]*np.array([1, -1, 1, -1])
            if self.nr == 5:
                uu[:, 4] = wave*.1*self.aux.wmax[4]
            uu = np.clip(uu, 0, self.aux.wmax[:self.nr])
            for j, u in enumerate(uu):
                xx[j+1, 13:] = u+(xx[j, 13:]-u)*np.exp(-.01/self.aux.taus[:self.nr])
        opt.set_initial(xs, xx.T/self.scale[:, None])
        opt.set_initial(us, uu.T/1000)
        return opt, X, U, objective, defects
