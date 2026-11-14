"""Centered, axisymmetric tilting module with coupled body/hinge momentum.

Research model: immutable legacy core is imported, not edited. A hinge stop is
an abort boundary, never a silent projection of angle or angular momentum.
"""
from copy import deepcopy
from dataclasses import replace
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT / 'quadcontrol_worktree'
sys.path.insert(0, str(REPO))
from core.params import ParamLoader
from core.dynamics import inertia_tensor_body_kgm2, state_derivative
from core.state import QuadState
from core.state.quaternion import rotation_from_quaternion
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.response_power import ResponsePlant
from experiments.tail_auxiliary.midpoint_response import motor_interval
from full_inversion_baseline import read

EY = np.array([0., 1., 0.])


def direction(alpha):
    return np.array([np.sin(alpha), 0., np.cos(alpha)])


def direction_prime(alpha):
    return np.array([np.cos(alpha), 0., -np.sin(alpha)])


class VectorPlant:
    def __init__(self, plan, group, slow=False):
        self.plan, self.group = plan, group
        source = ROOT / plan['source']
        protocol = read(source / 'protocol.json')
        base = ParamLoader().load(source / 'quad_params.yaml')
        physical = deepcopy(protocol['physical'])
        physical.update(main_lag_s=.03, tilt_deg=90 if group == 'L' else 0)
        if group in 'AB':
            physical['tail_cap_N'] = 0.
        self.params, self.cg, self.positions, self.meta = vehicle_factory(
            base, protocol, {'vehicle': 'A' if group == 'A' else 'C'}, physical)
        old = ResponsePlant(self.params, self.cg, self.positions, physical)
        self.kt, self.kq, self.eta, self.J, self.taus = old.kt, old.kq, old.eta, old.J, old.taus
        self.wmax = old.wmax
        self.main_matrix = old.matrix[:, :4]
        self.main_spin = old.axes[:4, 2]
        self.spin = physical['spin']
        self.kappa = physical['kappa_m']
        self.r = np.array([-physical['length_m'], 0., physical['height_m']]) - self.cg
        self.I0 = inertia_tensor_body_kgm2(self.params)
        self.jperp = plan['module']['transverse_inertia_kgm2'] if group != 'A' else 0.
        self.jparallel = plan['module']['axial_inertia_kgm2'] if group != 'A' else 0.
        self.active = group == 'C'
        self.servo = deepcopy(plan['servo'])
        if slow:
            self.servo['rate_command_degps'] = 60.
            self.servo['no_load_degps'] = 100.
        self.mass = self.params.body.mass_kg
        self.g = self.params.environment.gravity_mps2

    def initial(self):
        x = np.zeros(21)  # p,v,q,w,motor speeds,alpha,alpha_dot,electrical energy.
        x[2] = self.plan['task']['altitude_m']
        x[6] = 1.
        thrust = np.linalg.solve(self.main_matrix[[2, 3, 4, 5]], [self.mass*self.g, 0, 0, 0])
        x[13:17] = np.sqrt(thrust / self.kt[:4])
        x[18] = np.pi/2 if self.group == 'L' else 0.
        return x

    def module(self, alpha):
        d, dp = direction(alpha), direction_prime(alpha)
        D = self.jperp*np.eye(3) + (self.jparallel-self.jperp)*np.outer(d, d)
        Dp = (self.jparallel-self.jperp)*(np.outer(dp, d)+np.outer(d, dp))
        return D, Dp, d, dp

    def servo_torque(self, x, command):
        if not self.active:
            return 0.
        s = self.servo
        limit = np.deg2rad(s['command_limit_deg'])
        command = np.clip(command, -limit, limit)
        vmax = np.deg2rad(s['rate_command_degps'])
        vfree = np.deg2rad(s['no_load_degps'])
        vdes = vmax*np.tanh(s['angle_gain_per_s']*(command-x[18])/vmax)
        request = self.jperp*s['velocity_gain_per_s']*(vdes-x[19]) + s['damping_Nms']*x[19]
        upper = s['stall_torque_Nm']*max(0., 1.-max(x[19], 0.)/vfree)
        lower = -s['stall_torque_Nm']*max(0., 1.-max(-x[19], 0.)/vfree)
        return float(np.clip(request, lower, upper))

    def angular(self, x, motor_dot, command, aero=True):
        w, speeds, a, v = x[10:13], x[13:18], x[18], x[19]
        D, Dp, d, dp = self.module(a)
        I = self.I0+D
        thrust = self.kt*speeds**2
        wrench = self.main_matrix@thrust[:4]
        tailforce = thrust[4]*d
        wrench += np.r_[tailforce, np.cross(self.r, tailforce)-self.spin*self.kappa*tailforce]
        if not aero:
            wrench[:] = 0.
        hspin = np.array([0., 0., np.dot(self.main_spin*self.J[:4], speeds[:4])])
        hspin += self.spin*self.J[4]*speeds[4]*d
        hdot_spin = np.array([0., 0., np.dot(self.main_spin*self.J[:4], motor_dot[:4])])
        hdot_spin += self.spin*self.J[4]*(motor_dot[4]*d+speeds[4]*dp*v)
        h = hspin+self.jperp*v*EY
        bias = Dp@w*v + hdot_spin + np.cross(w, I@w+h)
        u = self.servo_torque(x, command)
        if self.active:
            qhinge = u-self.servo['damping_Nms']*v+.5*w@Dp@w+self.spin*self.J[4]*speeds[4]*np.dot(w, dp)
            # Schur complement of [I,Jp*ey;Jp*ey.T,Jp]. No hinge impulse.
            wd = np.linalg.solve(I-self.jperp*np.outer(EY, EY), wrench[3:]-bias-EY*qhinge)
            vd = qhinge/self.jperp-wd[1]
        else:
            wd = np.linalg.solve(I, wrench[3:]-bias)
            vd = 0.
        return wd, vd, wrench, I, h, u, Dp, d, dp

    def rhs(self, x, driver, command, aero=True):
        motor_dot = (driver-x[13:18])/self.taus
        wd, vd, wrench, I, h, u, Dp, d, dp = self.angular(x, motor_dot, command, aero)
        # Preserve the frozen translational/quaternion/core rigid-body equation.
        # Effective extra torque reproduces the coupled inertia solution above.
        w = x[10:13]
        q = x[6:10]/np.linalg.norm(x[6:10])
        state = QuadState(x[:3], x[3:6], q, w)
        equivalent_torque = self.I0@wd+np.cross(w, self.I0@w)
        dx = np.zeros(21)
        dx[:13] = state_derivative(state=state, params=self.params,
            total_thrust_N=0., torque_body_Nm=equivalent_torque,
            force_dist_world_N=state.rotation_wb@wrench[:3]).as_vector()
        dx[13:18] = motor_dot
        dx[18:20] = [x[19], vd] if self.active else [0., 0.]
        coupling = np.r_[self.main_spin*self.J[:4]*wd[2],
                        self.spin*self.J[4]*(np.dot(wd, d)+np.dot(w, dp)*x[19])]
        drag_torque = self.kq*x[13:18]**2 if aero else np.zeros(5)
        shaft = (self.J*motor_dot+coupling+drag_torque)*x[13:18]
        motor_power = np.maximum(shaft, 0)/self.eta
        servo_power = 0.
        if self.active:
            s = self.servo
            servo_power = s['idle_W']+s['stall_holding_W']*(u/s['stall_torque_Nm'])**2+max(0., u*x[19])/s['efficiency']
        dx[20] = motor_power.sum()+servo_power
        legacy = np.maximum(self.kq*x[13:18]**3+self.J*x[13:18]*motor_dot, 0)/self.eta
        diagnostic = dict(power_W=float(dx[20]), servo_W=float(servo_power), servo_torque_Nm=u,
                          spin_coupling_shaft_W=float(np.dot(coupling, x[13:18])),
                          legacy_rotor_W=float(legacy.sum()), motor_W=motor_power,
                          mechanical_input_W=float(shaft.sum()+u*x[19]),
                          hinge_damping_W=float(self.servo['damping_Nms']*x[19]**2 if self.active else 0.))
        return dx, diagnostic

    def raw_step(self, x, driver, command, dt, aero=True):
        # Exact held-driver rotor speeds at all stages; RK4 for body and hinge.
        mid, end, _ = motor_interval(x[13:18], driver, self.taus, self.J, self.kq, self.eta, dt)
        k1, d1 = self.rhs(x, driver, command, aero)
        y2 = x+dt*k1/2; y2[13:18] = mid
        k2, d2 = self.rhs(y2, driver, command, aero)
        y3 = x+dt*k2/2; y3[13:18] = mid
        k3, d3 = self.rhs(y3, driver, command, aero)
        y4 = x+dt*k3; y4[13:18] = end
        k4, d4 = self.rhs(y4, driver, command, aero)
        new = x+dt*(k1+2*k2+2*k3+k4)/6
        new[13:18] = end
        new[6:10] /= np.linalg.norm(new[6:10])
        return new, [d1, d2, d3, d4]

    def step(self, x, driver, command, dt):
        request = np.asarray(driver).copy()
        driver = np.clip(request, 0., self.wmax)
        main = np.dot(self.kt[:4], driver[:4]**2)
        if main > self.plan['power']['main_command_cap_N']:
            driver[:4] *= np.sqrt(self.plan['power']['main_command_cap_N']/main)
        clipped = bool(np.max(np.abs(driver-request)) > 1e-8)
        new, stages = self.raw_step(x, driver, command, dt)
        fraction = 1.
        cap = self.plan['power']['common_cap_W']
        if max(d['power_W'] for d in stages) > cap:
            low, high = 0., 1.
            best = self.raw_step(x, np.zeros(5), command, dt)
            if max(d['power_W'] for d in best[1]) > cap:
                raise RuntimeError('zero-driver power anchor infeasible')
            for _ in range(24):
                value = (low+high)/2
                trial = self.raw_step(x, value*driver, command, dt)
                if max(d['power_W'] for d in trial[1]) <= cap:
                    low, best = value, trial
                else:
                    high = value
            fraction = low
            driver *= low
            new, stages = best
        if abs(new[18]) > np.deg2rad(self.servo['angle_limit_deg'])+1e-8:
            raise RuntimeError('hinge reaches unmodelled mechanical stop')
        if abs(new[19]) > np.deg2rad(self.servo['no_load_degps'])+1e-6:
            raise RuntimeError('hinge exceeds declared speed envelope')
        record = dict(power_peak_W=max(d['power_W'] for d in stages),
                      servo_peak_W=max(d['servo_W'] for d in stages),
                      torque_peak_Nm=max(abs(d['servo_torque_Nm']) for d in stages),
                      fraction=fraction, clipped=clipped, driver=driver,
                      servo_energy_J=dt*sum(k*d['servo_W'] for k, d in zip([1, 2, 2, 1], stages))/6,
                      coupling_energy_J=dt*sum(k*d['spin_coupling_shaft_W'] for k, d in zip([1, 2, 2, 1], stages))/6)
        return new, record

    def angular_momentum_world(self, x):
        D, _, d, _ = self.module(x[18])
        h = np.array([0., 0., np.dot(self.main_spin*self.J[:4], x[13:17])])
        h += self.spin*self.J[4]*x[17]*d+self.jperp*x[19]*EY
        return rotation_from_quaternion(x[6:10])@((self.I0+D)@x[10:13]+h)

    def kinetic(self, x):
        D, _, d, _ = self.module(x[18])
        w = x[10:13]
        h = np.array([0., 0., np.dot(self.main_spin*self.J[:4], x[13:17])])
        h += self.spin*self.J[4]*x[17]*d+self.jperp*x[19]*EY
        return float(.5*w@(self.I0+D)@w + w@h + .5*self.jperp*x[19]**2 + .5*np.dot(self.J, x[13:18]**2))
