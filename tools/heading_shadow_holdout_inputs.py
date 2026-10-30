"""Independent analytical ENU/FLU motion-to-sensor boundary, not plant dynamics."""

import math

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix


def wrapped(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def series(t, offset, rate, terms):
    value = np.asarray(offset, dtype=float) + np.asarray(rate) * t
    derivative = np.asarray(rate, dtype=float).copy()
    second = np.zeros(3)
    for term in terms:
        axis, amplitude, frequency, phase = term
        angle = frequency * t + phase
        value[axis] += amplitude * math.sin(angle)
        derivative[axis] += amplitude * frequency * math.cos(angle)
        second[axis] -= amplitude * frequency**2 * math.sin(angle)
    return value, derivative, second


def kinematics(t, motion):
    position, velocity, acceleration = series(
        t, motion["position_offset"], motion["velocity"], motion["position_terms"]
    )
    euler, rates, _ = series(
        t, motion["euler_offset"], motion["euler_rates"], motion["euler_terms"]
    )
    roll, pitch, yaw = euler
    sr, cr, sp, cp, sy, cy = (
        math.sin(roll),
        math.cos(roll),
        math.sin(pitch),
        math.cos(pitch),
        math.sin(yaw),
        math.cos(yaw),
    )
    # Rz(yaw) Ry(pitch) Rx(roll), independently of filter/quaternion propagation.
    rotation = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    dr, dp, dy = rates
    omega = np.array([dr - dy * sp, dp * cr + dy * sr * cp, -dp * sr + dy * cr * cp])
    return position, velocity, acceleration, euler, rotation, omega


class MotionPackets:
    def __init__(self, config, calibration, primary_epoch):
        self.config, self.calibration, self.primary_epoch = config, calibration, primary_epoch
        seeds = np.random.SeedSequence(config["seed"]).spawn(2)
        self.imu_rng, self.aid_rng = [np.random.Generator(np.random.PCG64(s)) for s in seeds]
        self.index = 0
        self.audit = None

    def next(self):
        cfg, noise = self.config, self.calibration
        dt = cfg["imu_period_s"]
        t = round(self.index * dt, 9)
        midpoint = t - dt / 2 if self.index else t
        _, _, acceleration, _, rotation, omega = kinematics(midpoint, cfg["motion"])
        force = rotation.T @ (acceleration + np.array([0.0, 0.0, noise["gravity_mps2"]]))
        force += self.imu_rng.normal(0.0, noise["accel_density"] / math.sqrt(dt), 3)
        measured_omega = omega + self.imu_rng.normal(0.0, noise["gyro_density"] / math.sqrt(dt), 3)
        position, velocity, actual_acceleration, euler, _, _ = kinematics(t, cfg["motion"])
        self.audit = np.concatenate(([t], position, velocity, actual_acceleration, euler))
        aid = heading = None
        if self.index % round(noise["sample_period_s"] / dt) == 0:
            aid = PositionFix(t, position + self.aid_rng.normal(0.0, noise["position_std_m"], 3))
            heading = HeadingFix(
                t,
                wrapped(
                    euler[2]
                    + cfg["primary_bias_rad"]
                    + self.aid_rng.normal(0.0, cfg["primary_white_std_rad"])
                ),
                sensor_epoch=self.primary_epoch,
            )
        packet = NavigationMeasurements(
            ImuMeasurement(t, measured_omega, force),
            aid,
            heading,
            integrated_dt_s=dt if self.index else 0.0,
            delta_velocity_body_mps=force * dt if self.index else None,
            delta_angle_body_rad=measured_omega * dt if self.index else None,
        )
        self.index += 1
        return packet


def packet_from_row(row, epoch):
    mask = int(row[18])
    t = float(row[3])
    return NavigationMeasurements(
        ImuMeasurement(t, np.asarray(row[:3]), np.asarray(row[4:7])),
        PositionFix(t, np.asarray(row[14:17])) if mask & 4 else None,
        HeadingFix(t, float(row[17]), sensor_epoch=epoch) if mask & 8 else None,
        integrated_dt_s=float(row[13]),
        delta_velocity_body_mps=row[7:10] if mask & 1 else None,
        delta_angle_body_rad=row[10:13] if mask & 2 else None,
    )
