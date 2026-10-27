"""Bounded position rewind/replay around the unchanged sensor-only inertial EKF.

Only positions may arrive late. IMU intervals and heading remain chronological.
Historical corrections never edit an observation already returned to a controller.
"""

from collections import deque
from copy import deepcopy
from dataclasses import replace
import math

from core.contracts import ObservationProviderStatus
from estimation.navigation.filter import AidedInertialEstimator, NavigationEstimateRejected


def validate_delay_config(config):
    if (set(config) != {"model", "maximum_delay_s"}
            or config["model"] != "BOUNDED_POSITION_REPLAY_V1"):
        raise ValueError("Unknown delayed position fusion model/fields")
    bound = config["maximum_delay_s"]
    if isinstance(bound, bool) or not math.isfinite(bound) or not 0 < bound <= .04:
        raise ValueError("Position replay bound must be finite and at most 40ms")
    return float(bound)


class DelayedPositionEstimator:
    def __init__(self, config, *, gravity_mps2=9.80665):
        self.maximum_delay_s = validate_delay_config(config["delayed_position_fusion"])
        if config.get("process_covariance_model") != "INTERVAL_AVERAGE_IMU_V1":
            raise ValueError("Position replay requires matched interval covariance")
        self._filter = AidedInertialEstimator(config, gravity_mps2=gravity_mps2)
        self._history = deque()
        self.fusion_record = None
        self.delayed_updates = self.replayed_intervals = 0

    def __getattr__(self, name):
        return getattr(self._filter, name)

    def reset(self):
        self._filter.reset()
        self._history.clear()
        self.fusion_record = None
        self.delayed_updates = self.replayed_intervals = 0

    def initialize(self, packet, *, stationary_prior):
        return self._filter.initialize(packet, stationary_prior=stationary_prior)

    def update(self, packet):
        self.fusion_record = None
        if self.status is not ObservationProviderStatus.READY:
            raise NavigationEstimateRejected("Update requires READY estimator; no automatic recovery")
        try:
            self._filter._validate_packet(packet)
            fix, now = packet.position, packet.imu.time_s
            if fix is None or fix.time_s == now:
                before = deepcopy(self._filter)
                observation = self._filter.update(packet)
                self._history.append((packet, before))
            else:
                if fix.time_s <= self.position_received_time:
                    raise NavigationEstimateRejected("Position aiding timestamp is stale or repeated")
                if now - fix.time_s > self.maximum_delay_s + 1e-12:
                    raise NavigationEstimateRejected("Position delay exceeds bounded replay horizon")
                entries = list(self._history)
                index = next((i for i, (p, _) in enumerate(entries)
                              if p.imu.time_s == fix.time_s), None)
                if index is None or entries[index][0].position is not None:
                    raise NavigationEstimateRejected("Position sample has no unique retained IMU boundary")
                replay = deepcopy(entries[index][1])
                suffix = [p for p, _ in entries[index:]] + [replace(packet, position=None)]
                suffix[0] = replace(suffix[0], position=fix)
                rebuilt, innovation = [], None
                for p in suffix:
                    rebuilt.append((p, deepcopy(replay)))
                    observation = replay.update(p)
                    if p.position is not None:
                        innovation = deepcopy(replay.innovation_records["position"])
                # Expose the arriving position's historical innovation alongside any
                # current heading innovation. It is not recomputed at arrival time.
                replay.innovation_records["position"] = innovation
                self._filter = replay
                self._history = deque(entries[:index] + rebuilt)
                self.fusion_record = {
                    "sample_time_s": fix.time_s, "arrival_time_s": now,
                    "delay_s": now - fix.time_s,
                    "replayed_intervals": len(suffix),
                    "accepted": innovation["accepted"], "nis": innovation["nis"],
                    "accepted_position_time_s": self.position_time,
                }
                self.delayed_updates += 1
                self.replayed_intervals += len(suffix)
            while (self._history and
                   now - self._history[0][0].imu.time_s > self.maximum_delay_s + 1e-12):
                self._history.popleft()
            return observation
        except Exception:
            self._filter.status = ObservationProviderStatus.INVALID
            raise


def navigation_estimator(config, *, gravity_mps2=9.80665):
    if "delayed_position_fusion" in config:
        return DelayedPositionEstimator(config, gravity_mps2=gravity_mps2)
    return AidedInertialEstimator(config, gravity_mps2=gravity_mps2)
