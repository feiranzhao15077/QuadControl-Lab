"""Ten-error-state Schmidt-style heading fusion with one constant consider bias.

The calibration mean and variance are fixed. State/bias cross covariance evolves;
the calibration variance is never re-counted as new independent white noise.
Only a fresh estimator with independent initialization data is supported.
"""

import math
from dataclasses import replace

import numpy as np

from core.contracts import ObservationProviderStatus
from core.state import quaternion_multiply, rotation_from_quaternion, skew_symmetric
from estimation.navigation.filter import (
    AidedInertialEstimator,
    NavigationEstimateRejected,
    heading_jacobian,
    propagate,
    rotation_increment,
    wrap,
)
from estimation.navigation.noise_covariance import interval_covariance


class HeadingConsiderEstimator(AidedInertialEstimator):
    def __init__(self, config, admission, *, gravity_mps2=9.80665):
        if (
            not admission["active"]
            or config.get("process_covariance_model") != "INTERVAL_AVERAGE_IMU_V1"
        ):
            raise ValueError(
                "Consider fusion requires admitted calibration and matched IMU covariance"
            )
        self.bias_mean_rad = float(admission["mean_rad"])
        self.bias_variance_rad2 = float(admission["std_rad"]) ** 2
        self.expected_heading_epoch = (
            admission["sensor_epoch"]
            if admission["model"] == "INDEPENDENT_PRIOR_HEADING_EPOCH_CONSIDER_V2"
            else None
        )
        self._initialized_once = False
        super().__init__(config, gravity_mps2=gravity_mps2)

    def reset(self):
        if getattr(self, "_initialized_once", False):
            raise NavigationEstimateRejected("No hot reset of calibrated estimator")
        super().reset()

    def initialize(self, packet, *, stationary_prior):
        if packet.heading is None:
            raise NavigationEstimateRejected("Calibrated initialization requires heading")
        fix = packet.heading
        corrected = replace(
            packet,
            heading=replace(fix, yaw_rad=wrap(fix.yaw_rad - self.bias_mean_rad)),
        )
        try:
            super().initialize(corrected, stationary_prior=stationary_prior)
            covariance = np.zeros((10, 10))
            covariance[:9, :9] = self.covariance
            # True-minus-nominal yaw error contains -e_b. Express world yaw in
            # the same right/body tangent as the inherited navigation model.
            direction = np.zeros(9)
            direction[6:9] = rotation_from_quaternion(self.quaternion).T @ np.array([0.0, 0.0, 1.0])
            covariance[:9, :9] += self.bias_variance_rad2 * np.outer(direction, direction)
            covariance[:9, 9] = covariance[9, :9] = -self.bias_variance_rad2 * direction
            covariance[9, 9] = self.bias_variance_rad2
            self.covariance = covariance
            self.minimum_eigenvalue = float(np.linalg.eigvalsh(covariance).min())
            self._initialized_once = True
            return self._observation(packet)
        except Exception:
            self.status = ObservationProviderStatus.INVALID
            raise

    def _validate_packet(self, packet):
        super()._validate_packet(packet)
        if (
            self.expected_heading_epoch is not None
            and packet.heading is not None
            and packet.heading.sensor_epoch != self.expected_heading_epoch
        ):
            raise NavigationEstimateRejected("Heading sensor epoch missing or mismatched")

    def _correct(self, residual, jacobian, variance, limit, *, kind=None):
        noise = np.eye(len(residual)) * variance
        innovation = jacobian @ self.covariance @ jacobian.T + noise
        nis = float(residual @ np.linalg.solve(innovation, residual))
        self.innovation_records[kind] = {
            "residual": residual.tolist(),
            "innovation_covariance": innovation.tolist(),
            "measurement_variance": variance,
            "nis": nis,
            "limit": limit,
            "accepted": math.isfinite(nis) and nis <= limit,
        }
        if not math.isfinite(nis) or nis > limit:
            if (
                kind == "position"
                and self.config.get("position_rejection_policy")
                and math.isfinite(nis)
            ):
                self.position_rejections += 1
                self.consecutive_position_rejections += 1
                tolerated = self.consecutive_position_rejections == 1 and nis <= 4 * limit
                self.innovation_records[kind].update(
                    decision="PREDICTION_ONLY" if tolerated else "TERMINATE",
                    consecutive_rejections=self.consecutive_position_rejections,
                )
                if tolerated:
                    return nis
            raise NavigationEstimateRejected(f"Aiding innovation rejected: NIS={nis}")
        if kind == "position":
            self.consecutive_position_rejections = 0
        gain = np.linalg.solve(innovation, jacobian @ self.covariance).T
        gain[9] = 0.0  # Schmidt consider parameter: never update its mean or variance.
        delta = gain @ residual
        self.position += delta[:3]
        self.velocity += delta[3:6]
        self.quaternion = quaternion_multiply(self.quaternion, rotation_increment(delta[6:9]))
        self.quaternion /= np.linalg.norm(self.quaternion)
        update = np.eye(10) - gain @ jacobian
        self.covariance = update @ self.covariance @ update.T + gain @ noise @ gain.T
        reset = np.eye(10)
        reset[6:9, 6:9] -= 0.5 * skew_symmetric(delta[6:9])
        self.covariance = reset @ self.covariance @ reset.T
        return nis

    def update(self, packet):
        if self.status is not ObservationProviderStatus.READY or self.previous_imu is None:
            raise NavigationEstimateRejected("Update requires READY calibrated estimator")
        try:
            self._validate_packet(packet)
            dt = packet.imu.time_s - self.previous_imu.time_s
            if not 0 < dt <= self.config["maximum_imu_interval_s"] + 1e-12:
                raise NavigationEstimateRejected("IMU timestamp is repeated, stale or missing")
            if (
                abs(packet.integrated_dt_s - dt) > 1e-12
                or packet.delta_velocity_body_mps is None
                or packet.delta_angle_body_rad is None
            ):
                raise NavigationEstimateRejected(
                    "IMU integration window does not match its timestamps"
                )
            force, omega = packet.delta_velocity_body_mps / dt, packet.delta_angle_body_rad / dt
            noise = interval_covariance(
                self.quaternion,
                force,
                omega,
                dt,
                self.config["accel_noise_density_mps2_sqrt_hz"],
                self.config["gyro_noise_density_radps_sqrt_hz"],
            )
            self.position, self.velocity, self.quaternion, f = propagate(
                self.position, self.velocity, self.quaternion, force, omega, dt, self.gravity
            )
            transition, process = np.eye(10), np.zeros((10, 10))
            transition[:9, :9], process[:9, :9] = f, noise
            self.covariance = transition @ self.covariance @ transition.T + process
            self.innovation_records = {}
            if packet.position is not None:
                if (
                    packet.position.time_s <= self.position_received_time
                    or packet.position.time_s != packet.imu.time_s
                ):
                    raise NavigationEstimateRejected(
                        "Position aiding timestamp is stale or repeated"
                    )
                h = np.zeros((3, 10))
                h[:, :3] = np.eye(3)
                self.last_position_nis = self._correct(
                    packet.position.position_enu_m - self.position,
                    h,
                    self.config["position_fix_std_m"] ** 2,
                    self.config["position_nis_limit"],
                    kind="position",
                )
                self.position_received_time = packet.position.time_s
                if self.innovation_records["position"]["accepted"]:
                    self.position_time = packet.position.time_s
            if packet.heading is not None:
                if (
                    packet.heading.time_s <= self.heading_time
                    or packet.heading.time_s != packet.imu.time_s
                ):
                    raise NavigationEstimateRejected(
                        "Heading aiding timestamp is stale or repeated"
                    )
                yaw, h9 = heading_jacobian(self.quaternion)
                h = np.column_stack((h9, np.ones(1)))
                self.last_heading_nis = self._correct(
                    np.array([wrap(packet.heading.yaw_rad - yaw - self.bias_mean_rad)]),
                    h,
                    self.config["heading_fix_std_rad"] ** 2,
                    self.config["heading_nis_limit"],
                    kind="heading",
                )
                self.heading_time = packet.heading.time_s
            if (
                packet.imu.time_s - min(self.position_time, self.heading_time)
                > self.config["maximum_aiding_age_s"] + 1e-12
            ):
                raise NavigationEstimateRejected("Position or heading aiding is stale")
            self.covariance = (self.covariance + self.covariance.T) / 2
            self.minimum_eigenvalue = float(np.linalg.eigvalsh(self.covariance).min())
            if self.minimum_eigenvalue < self.config["minimum_covariance_eigenvalue"]:
                raise NavigationEstimateRejected(
                    "Estimator covariance is not positive semidefinite"
                )
            if not all(
                np.all(np.isfinite(v))
                for v in (self.position, self.velocity, self.quaternion, self.covariance)
            ):
                raise NavigationEstimateRejected("Estimator state is non-finite")
            self.previous_imu = packet.imu
            return self._observation(packet)
        except Exception:
            self.status = ObservationProviderStatus.INVALID
            raise
