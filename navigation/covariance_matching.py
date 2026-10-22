"""Declared sensor calibration to filter Q/R/P0; never reads samples or truth."""

import math

from estimation.navigation.noise_covariance import MODEL


def matched_estimator(base, noise, *, imu_dt_s=0.005, gravity_mps2=9.80665):
    result = dict(base)
    values = [float(noise[k]) for k in ("position_std_m", "accel_density", "gyro_density")]
    if not all(math.isfinite(v) and v >= 0 for v in values):
        raise ValueError("Declared noise must be finite and nonnegative")
    if not any(values):
        return result  # Exact legacy zero-noise path, including numeric regularizers.
    if values[0] <= 0:
        raise ValueError("This matching protocol requires a positive position variance")
    if not all(math.isfinite(v) and v > 0 for v in (imu_dt_s, gravity_mps2)):
        raise ValueError("Invalid declared IMU interval or gravity")
    result.update(
        position_fix_std_m=values[0],
        initial_position_std_m=values[0],
        accel_noise_density_mps2_sqrt_hz=values[1],
        gyro_noise_density_radps_sqrt_hz=values[2],
        initial_velocity_std_mps=0.0,  # The existing explicit stationary prior.
        initial_attitude_std_rad=max(
            values[1] / math.sqrt(imu_dt_s) / gravity_mps2,
            base["heading_fix_std_rad"],
        ),
        process_covariance_model=MODEL,
    )
    # The scalar attitude prior conservatively bounds gravity-alignment tilt
    # noise and the unchanged ideal-heading numeric regularizer. No truth input.
    return result
