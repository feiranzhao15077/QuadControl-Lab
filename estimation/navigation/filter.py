"""Nine-error-state inertial EKF with local quaternion error and position/yaw aids.

Only measurement contracts enter this module. Biases are known zero in this protocol;
it is not an implementation of PX4 EKF2 or a general sensor-noise/bias solution.
"""

from __future__ import annotations

import math

import numpy as np

from core.contracts import ControllerObservation, ObservationProviderStatus, ObservationSource
from core.contracts.navigation_measurement import NavigationMeasurements
from core.state import (
    QuadState,
    euler_zyx_from_quaternion,
    quaternion_from_euler_zyx,
    quaternion_multiply,
    rotation_from_quaternion,
    skew_symmetric,
)


class NavigationEstimateRejected(RuntimeError):
    """An invalid/stale measurement or estimate cannot cross the control boundary."""


def rotation_increment(vector: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(vector))
    factor = 0.5 * np.sinc(angle / (2 * np.pi))
    return np.r_[math.cos(angle / 2), factor * vector]


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def propagate(position, velocity, quaternion, force, omega, dt, gravity):
    """Midpoint nominal integration and its nine-dimensional local-error Jacobian."""
    half = rotation_increment(omega * dt / 2)
    rotation_half_body = rotation_from_quaternion(half)
    midpoint = quaternion_multiply(quaternion, half)
    rotation = rotation_from_quaternion(midpoint)
    acceleration = rotation @ force + np.array([0.0, 0.0, -gravity])
    p_next = position + velocity * dt + 0.5 * acceleration * dt**2
    v_next = velocity + acceleration * dt
    q_next = quaternion_multiply(quaternion, rotation_increment(omega * dt))
    q_next /= np.linalg.norm(q_next)
    transition = np.eye(9)
    coupling = -rotation @ skew_symmetric(force) @ rotation_half_body.T
    transition[:3, 3:6] = np.eye(3) * dt
    transition[:3, 6:9] = 0.5 * coupling * dt**2
    transition[3:6, 6:9] = coupling * dt
    transition[6:9, 6:9] = rotation_from_quaternion(rotation_increment(-omega * dt))
    return p_next, v_next, q_next, transition


def heading_jacobian(quaternion):
    roll, pitch, yaw = euler_zyx_from_quaternion(quaternion)
    cosine = math.cos(pitch)
    if abs(cosine) < 0.1:
        raise NavigationEstimateRejected("Heading geometry is outside the navigation envelope")
    jacobian = np.zeros((1, 9))
    jacobian[0, 7:9] = [math.sin(roll) / cosine, math.cos(roll) / cosine]
    return yaw, jacobian


class AidedInertialEstimator:
    def __init__(self, config: dict, *, gravity_mps2: float = 9.80665):
        self.config = dict(config)
        if self.config.get("process_covariance_model") not in {None, "INTERVAL_AVERAGE_IMU_V1"}:
            raise ValueError("Unknown navigation process covariance model")
        policy = self.config.get("position_rejection_policy")
        if policy not in {None, "BOUNDED_SINGLE_POSITION_REJECTION_V1"}:
            raise ValueError("Unknown position rejection policy")
        if policy and self.config.get("process_covariance_model") != "INTERVAL_AVERAGE_IMU_V1":
            raise ValueError("Bounded rejection requires matched process covariance")
        self.gravity = float(gravity_mps2)
        self.reset()

    def reset(self):
        self.status = ObservationProviderStatus.UNINITIALIZED
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.quaternion = np.array([1.0, 0.0, 0.0, 0.0])
        initial_std = (
            [self.config["initial_position_std_m"]] * 3
            + [self.config["initial_velocity_std_mps"]] * 3
            + [self.config["initial_attitude_std_rad"]] * 3
        )
        self.covariance = np.diag(np.square(initial_std))
        self.minimum_eigenvalue = float(np.diag(self.covariance).min())
        self.previous_imu = None
        self.position_time = self.heading_time = None
        self.last_position_nis = self.last_heading_nis = 0.0
        self.innovation_records = {}
        self.position_received_time = None
        self.position_rejections = 0
        self.consecutive_position_rejections = 0

    def _validate_packet(self, packet):
        if not isinstance(packet, NavigationMeasurements):
            raise NavigationEstimateRejected("Expected sensor-only NavigationMeasurements")
        time_s = packet.imu.time_s
        for fix, source in (
            (packet.position, "SIMULATED_POSITION_FIX"),
            (packet.heading, "SIMULATED_HEADING_FIX"),
        ):
            if fix is not None and (fix.source != source or fix.time_s > time_s + 1e-12):
                raise NavigationEstimateRejected("Invalid aiding source or future timestamp")

    def initialize(self, packet: NavigationMeasurements, *, stationary_prior: bool):
        if self.status is not ObservationProviderStatus.UNINITIALIZED:
            raise NavigationEstimateRejected("Initialization requires a fresh estimator")
        try:
            self._validate_packet(packet)
            if self.config.get("position_rejection_policy"):
                # Radial 99.9% Gaussian confidence ellipsoid enclosing sphere,
                # not a guarantee about unbounded Gaussian tails or measured truth.
                radius = math.sqrt(16.27) * self.config["initial_position_std_m"]
                if radius > self.config["initial_position_budget_m"]:
                    raise NavigationEstimateRejected(
                        f"LOCALIZATION_PRECISION_INSUFFICIENT: initial radius={radius}m"
                    )
            if stationary_prior is not True or packet.position is None or packet.heading is None:
                raise NavigationEstimateRejected(
                    "Initialization requires explicit stationary prior and both aiding fixes"
                )
            force = packet.imu.specific_force_body_mps2
            if (
                abs(np.linalg.norm(force) - self.gravity)
                > self.config["initial_force_norm_tolerance_mps2"]
                or np.linalg.norm(packet.imu.angular_velocity_body_radps)
                > self.config["initial_gyro_limit_radps"]
            ):
                raise NavigationEstimateRejected(
                    "Initialization is not gravity dominated / stationary"
                )
            if (
                packet.position.time_s != packet.imu.time_s
                or packet.heading.time_s != packet.imu.time_s
            ):
                raise NavigationEstimateRejected("Initialization fixes must be simultaneous")
            roll = math.atan2(force[1], force[2])
            pitch = math.atan2(-force[0], math.hypot(force[1], force[2]))
            self.quaternion = quaternion_from_euler_zyx(roll, pitch, packet.heading.yaw_rad)
            self.position = packet.position.position_enu_m.copy()
            self.velocity = np.zeros(3)  # Declared stationary prior, never plant velocity.
            self.previous_imu = packet.imu
            self.position_time = packet.position.time_s
            self.position_received_time = packet.position.time_s
            self.heading_time = packet.heading.time_s
            self.status = ObservationProviderStatus.READY
            return self._observation(packet)
        except Exception:
            self.status = ObservationProviderStatus.INVALID
            raise

    def _correct(self, residual, jacobian, variance, limit, *, kind=None):
        noise = np.eye(len(residual)) * variance
        innovation = jacobian @ self.covariance @ jacobian.T + noise
        nis = float(residual @ np.linalg.solve(innovation, residual))
        if self.config.get("process_covariance_model"):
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
                    return nis  # No correction, no covariance reduction, no freshness renewal.
            raise NavigationEstimateRejected(f"Aiding innovation rejected: NIS={nis}")
        if kind == "position":
            self.consecutive_position_rejections = 0
        gain = np.linalg.solve(innovation, jacobian @ self.covariance).T
        delta = gain @ residual
        self.position += delta[:3]
        self.velocity += delta[3:6]
        self.quaternion = quaternion_multiply(self.quaternion, rotation_increment(delta[6:9]))
        self.quaternion /= np.linalg.norm(self.quaternion)
        residual_map = np.eye(9) - gain @ jacobian
        self.covariance = residual_map @ self.covariance @ residual_map.T + gain @ noise @ gain.T
        reset = np.eye(9)
        reset[6:9, 6:9] -= 0.5 * skew_symmetric(delta[6:9])
        self.covariance = reset @ self.covariance @ reset.T
        return nis

    def update(self, packet: NavigationMeasurements):
        if self.status is not ObservationProviderStatus.READY or self.previous_imu is None:
            raise NavigationEstimateRejected(
                "Update requires READY estimator; no automatic recovery"
            )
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
            force = packet.delta_velocity_body_mps / dt
            omega = packet.delta_angle_body_rad / dt
            if self.config.get("process_covariance_model"):
                from estimation.navigation.noise_covariance import interval_covariance

                noise = interval_covariance(
                    self.quaternion,
                    force,
                    omega,
                    dt,
                    self.config["accel_noise_density_mps2_sqrt_hz"],
                    self.config["gyro_noise_density_radps_sqrt_hz"],
                )
                self.innovation_records = {}
            self.position, self.velocity, self.quaternion, transition = propagate(
                self.position, self.velocity, self.quaternion, force, omega, dt, self.gravity
            )
            accel_variance = self.config["accel_noise_density_mps2_sqrt_hz"] ** 2
            gyro_variance = self.config["gyro_noise_density_radps_sqrt_hz"] ** 2
            if not self.config.get("process_covariance_model"):
                noise = np.zeros((9, 9))
                noise[:3, :3] = np.eye(3) * accel_variance * dt**3 / 3
                noise[3:6, 3:6] = np.eye(3) * accel_variance * dt
                noise[:3, 3:6] = noise[3:6, :3] = np.eye(3) * accel_variance * dt**2 / 2
                noise[6:9, 6:9] = np.eye(3) * gyro_variance * dt
            self.covariance = transition @ self.covariance @ transition.T + noise
            if packet.position is not None:
                if (
                    packet.position.time_s <= self.position_received_time
                    or packet.position.time_s != packet.imu.time_s
                ):
                    raise NavigationEstimateRejected(
                        "Position aiding timestamp is stale or repeated"
                    )
                jacobian = np.zeros((3, 9))
                jacobian[:, :3] = np.eye(3)
                self.last_position_nis = self._correct(
                    packet.position.position_enu_m - self.position,
                    jacobian,
                    self.config["position_fix_std_m"] ** 2,
                    self.config["position_nis_limit"],
                    kind="position",
                )
                self.position_received_time = packet.position.time_s
                if not self.config.get("position_rejection_policy") or self.innovation_records[
                    "position"
                ]["accepted"]:
                    self.position_time = packet.position.time_s
            if packet.heading is not None:
                if (
                    packet.heading.time_s <= self.heading_time
                    or packet.heading.time_s != packet.imu.time_s
                ):
                    raise NavigationEstimateRejected(
                        "Heading aiding timestamp is stale or repeated"
                    )
                yaw, jacobian = heading_jacobian(self.quaternion)
                self.last_heading_nis = self._correct(
                    np.array([wrap(packet.heading.yaw_rad - yaw)]),
                    jacobian,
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
            self.covariance = 0.5 * (self.covariance + self.covariance.T)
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

    def _observation(self, packet):
        return ControllerObservation(
            state=QuadState(
                position_world_m=self.position,
                velocity_world_mps=self.velocity,
                attitude_wb=self.quaternion,
                angular_velocity_body_radps=packet.imu.angular_velocity_body_radps,
            ),
            timestamp=packet.imu.time_s,
            validity=True,
            source=ObservationSource.ESTIMATED,
        )
