"""Opt-in dual-position estimator for a narrowly scoped simulated recovery.

Both filters consume the same IMU and heading; only their position fixes are
independent.  This module accepts measurements only and never reads plant state.
"""

import math
from dataclasses import replace

import numpy as np

from core.contracts import ObservationProviderStatus
from core.contracts.navigation_measurement import PositionFix
from estimation.navigation.filter import AidedInertialEstimator, NavigationEstimateRejected

BACKUP_SOURCE = "SIMULATED_BACKUP_POSITION_FIX"


class BackupPositionEstimator(AidedInertialEstimator):
    """Existing EKF mathematics with an explicitly identified backup position source."""

    def _validate_packet(self, packet):
        fix = packet.position
        if fix is not None:
            if fix.source != BACKUP_SOURCE:
                raise NavigationEstimateRejected("Backup position source is wrong")
            # The inherited validator recognizes the primary source name.  This
            # temporary copy only validates common time/type rules; update still
            # consumes the original backup measurement.
            packet = replace(packet, position=PositionFix(fix.time_s, fix.position_enu_m))
        super()._validate_packet(packet)


class PositionFailover:
    """Keep a shadow EKF and select it only after a specific primary position timeout."""

    def __init__(self, primary, estimator_config, settings, *, gravity_mps2):
        fields = {
            "model",
            "backup_seed",
            "backup_position_std_m",
            "backup_dropout_start_s",
            "agreement_max_age_s",
            "position_difference_limit_m",
            "velocity_difference_limit_mps",
            "backup_position_max_age_s",
        }
        if set(settings) != fields or settings["model"] != "SHADOW_POSITION_RECOVERY_V1":
            raise ValueError("Unknown recovery model or settings")
        if type(settings["backup_seed"]) is not int or settings["backup_seed"] < 0:
            raise ValueError("Backup seed must be a nonnegative integer")
        for key in (
            "backup_position_std_m",
            "agreement_max_age_s",
            "position_difference_limit_m",
            "velocity_difference_limit_mps",
            "backup_position_max_age_s",
        ):
            v = settings[key]
            if isinstance(v, bool) or not math.isfinite(v) or v <= 0:
                raise ValueError(f"Invalid recovery setting: {key}")
        dropout = settings["backup_dropout_start_s"]
        if dropout is not None and (
            isinstance(dropout, bool) or not math.isfinite(dropout) or dropout <= 0
        ):
            raise ValueError("Invalid backup dropout start")
        if settings["backup_position_std_m"] != estimator_config["position_fix_std_m"]:
            raise ValueError("Backup position noise must match the declared EKF covariance")
        self.primary = primary
        backup_config = dict(estimator_config)
        backup_config.pop("delayed_position_fusion", None)
        self.backup = BackupPositionEstimator(backup_config, gravity_mps2=gravity_mps2)
        self.settings = dict(settings)
        self.active = "PRIMARY"
        self.last_agreement = None
        self.backup_error = None
        self.switch_event = None
        self.pending_event = None

    @property
    def active_filter(self):
        return self.backup if self.active == "BACKUP" else self.primary

    def _backup_update(self, packet, backup_fix, initial):
        if self.backup_error is not None:
            return None
        try:
            backup_packet = replace(packet, position=backup_fix)
            if initial:
                return self.backup.initialize(backup_packet, stationary_prior=True)
            return self.backup.update(backup_packet)
        except NavigationEstimateRejected as error:
            self.backup_error = str(error)
            if self.active == "BACKUP":
                raise
            return None

    def process(self, packet, backup_fix, *, initial=False):
        backup_observation = self._backup_update(packet, backup_fix, initial)
        if self.active == "BACKUP":
            if backup_observation is None:
                raise NavigationEstimateRejected("Backup localization unavailable")
            return backup_observation
        try:
            primary_observation = (
                self.primary.initialize(packet, stationary_prior=True)
                if initial
                else self.primary.update(packet)
            )
        except NavigationEstimateRejected as error:
            now = packet.imu.time_s
            position_time = self.primary.position_time
            heading_time = self.primary.heading_time
            age_limit = self.primary.config["maximum_aiding_age_s"]
            position_timeout = (
                str(error) == "Position or heading aiding is stale"
                and position_time is not None
                and now - position_time > age_limit + 1e-12
                and heading_time is not None
                and now - heading_time <= age_limit + 1e-12
            )
            agreement = self.last_agreement
            fresh_agreement = (
                agreement is not None
                and 0 <= now - agreement["time_s"] <= self.settings["agreement_max_age_s"] + 1e-12
                and agreement["position_difference_m"]
                <= self.settings["position_difference_limit_m"]
                and agreement["velocity_difference_mps"]
                <= self.settings["velocity_difference_limit_mps"]
            )
            backup_fresh = (
                backup_observation is not None
                and self.backup.status is ObservationProviderStatus.READY
                and self.backup.position_time is not None
                and 0
                <= now - self.backup.position_time
                <= self.settings["backup_position_max_age_s"] + 1e-12
                and backup_observation.timestamp == now
            )
            if not (position_timeout and fresh_agreement and backup_fresh):
                raise NavigationEstimateRejected(
                    f"Primary rejected ({error}); recovery unavailable: "
                    f"position_timeout={position_timeout}, agreement={fresh_agreement}, "
                    f"backup_fresh={backup_fresh}, backup_error={self.backup_error}"
                ) from error
            self.active = "BACKUP"
            self.switch_event = {
                "kind": "position_failover",
                "time_s": now,
                "reason": str(error),
                "primary_position_time_s": position_time,
                "backup_position_time_s": self.backup.position_time,
                "backup_source": BACKUP_SOURCE,
                "shared_sensors": ["IMU", "HEADING"],
                "last_agreement": dict(agreement),
            }
            self.pending_event = self.switch_event
            return backup_observation
        if backup_observation is not None:
            p, b = primary_observation.state, backup_observation.state
            self.last_agreement = {
                "time_s": packet.imu.time_s,
                "position_difference_m": float(
                    np.linalg.norm(p.position_world_m - b.position_world_m)
                ),
                "velocity_difference_mps": float(
                    np.linalg.norm(p.velocity_world_mps - b.velocity_world_mps)
                ),
            }
        return primary_observation

    def pop_event(self):
        event, self.pending_event = self.pending_event, None
        return event
