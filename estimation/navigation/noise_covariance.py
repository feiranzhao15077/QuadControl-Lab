"""First-order covariance of the actual interval-average IMU packet model."""

import math

import numpy as np

from core.state import rotation_from_quaternion, skew_symmetric

MODEL = "INTERVAL_AVERAGE_IMU_V1"


def right_jacobian(vector):
    squared = float(vector @ vector)
    if squared < 1e-8:
        a = 0.5 - squared / 24 + squared**2 / 720
        b = 1 / 6 - squared / 120 + squared**2 / 5040
    else:
        angle = math.sqrt(squared)
        a = (1 - math.cos(angle)) / squared
        b = (angle - math.sin(angle)) / (squared * angle)
    skew = skew_symmetric(vector)
    return np.eye(3) - a * skew + b * skew @ skew


def interval_covariance(quaternion, force, omega, dt, accel_density, gyro_density):
    """G diag(n_a²/dt, n_g²/dt) Gᵀ, with p/v/right-attitude local errors.

    One constant average error is shared by each interval's rate and delta.
    Includes the gyro effect on midpoint force rotation and its cross covariance.
    Density units and dt scaling match WhiteMeasurementNoise, without RNG access.
    """
    from estimation.navigation.filter import rotation_increment

    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Covariance interval must be finite and positive")
    if not all(math.isfinite(n) and n >= 0 for n in (accel_density, gyro_density)):
        raise ValueError("Noise densities must be finite and nonnegative")
    rotation = rotation_from_quaternion(quaternion)
    midpoint = rotation @ rotation_from_quaternion(rotation_increment(omega * dt / 2))
    coupling = -midpoint @ skew_symmetric(force) @ right_jacobian(omega * dt / 2) * dt / 2
    influence = np.zeros((9, 6))
    influence[:3, :3] = midpoint * dt**2 / 2
    influence[3:6, :3] = midpoint * dt
    influence[:3, 3:] = coupling * dt**2 / 2
    influence[3:6, 3:] = coupling * dt
    influence[6:, 3:] = right_jacobian(omega * dt) * dt
    variance = np.array([accel_density**2 / dt] * 3 + [gyro_density**2 / dt] * 3)
    return (influence * variance) @ influence.T
