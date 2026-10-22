"""Seeded sensor-only white noise; physical state and filter remain separate."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import NavigationMeasurements, PositionFix


class WhiteMeasurementNoise:
    """Independent PCG64 streams; one average IMU error per emitted interval.

    A continuous density n has sampled standard deviation n/sqrt(dt), hence
    integrated standard deviation n*sqrt(dt). The instantaneous gyro delivered
    to control and the integrated gyro use the SAME error for that interval.
    No clipping, resampling, bias, delay, dropout or physical-state modification.
    """

    def __init__(self, config, imu_period_s):
        expected = {"seed", "position_std_m", "accel_density", "gyro_density", "model"}
        if set(config) != expected or config["model"] != "INDEPENDENT_GAUSSIAN_WHITE_V1":
            raise ValueError("Unknown noise model/fields")
        if type(config["seed"]) is not int or config["seed"] < 0:
            raise ValueError("Noise seed must be a nonnegative integer")
        for key in ("position_std_m", "accel_density", "gyro_density"):
            value = config[key]
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError("Noise standard deviations must be finite and nonnegative")
        if not math.isfinite(imu_period_s) or imu_period_s <= 0:
            raise ValueError("IMU period must be positive and finite")
        self.config = dict(config)
        self.period = imu_period_s
        self.gyro_rng, self.accel_rng, self.position_rng = (
            np.random.Generator(np.random.PCG64(child))
            for child in np.random.SeedSequence(config["seed"]).spawn(3)
        )
        self.last_time = None

    def apply(self, packet: NavigationMeasurements):
        if self.last_time is None:
            if packet.integrated_dt_s != 0:
                raise ValueError("First noise packet must have no integration window")
        elif (
            packet.imu.time_s <= self.last_time
            or abs(packet.imu.time_s - self.last_time - packet.integrated_dt_s) > 1e-12
        ):
            raise ValueError("Noise integration window must match packet timestamps")
        dt = packet.integrated_dt_s or self.period
        gyro = self.gyro_rng.standard_normal(3) * self.config["gyro_density"] / math.sqrt(dt)
        accel = self.accel_rng.standard_normal(3) * self.config["accel_density"] / math.sqrt(dt)
        position = (
            self.position_rng.standard_normal(3) * self.config["position_std_m"]
            if packet.position is not None
            else None
        )
        self.last_time = packet.imu.time_s
        if not any(self.config[k] for k in ("gyro_density", "accel_density", "position_std_m")):
            result = packet  # Exact zero model preserves historical floating-point bytes.
        else:
            result = replace(
                packet,
                imu=ImuMeasurement(
                    packet.imu.time_s,
                    packet.imu.angular_velocity_body_radps + gyro,
                    packet.imu.specific_force_body_mps2 + accel,
                ),
                position=PositionFix(
                    packet.position.time_s,
                    packet.position.position_enu_m + position,
                    source=packet.position.source,
                )
                if packet.position is not None
                else None,
                delta_velocity_body_mps=(
                    packet.delta_velocity_body_mps + accel * dt
                    if packet.delta_velocity_body_mps is not None
                    else None
                ),
                delta_angle_body_rad=(
                    packet.delta_angle_body_rad + gyro * dt
                    if packet.delta_angle_body_rad is not None
                    else None
                ),
            )
        return result, {
            "time_s": packet.imu.time_s,
            "integrated_dt_s": packet.integrated_dt_s,
            "sample_interval_s": dt,
            "gyro_error_radps": gyro.tolist(),
            "accel_error_mps2": accel.tolist(),
            "position_error_m": position.tolist() if position is not None else None,
        }
