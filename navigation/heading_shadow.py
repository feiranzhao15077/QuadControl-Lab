"""Bounded causal sensor-only drift observer. Reports only; no control authority."""

import copy
import math
from collections import deque
from dataclasses import replace
from time import perf_counter

from navigation.heading_gyro_constraint import identify_gyro, preintegrate_gyro
from navigation.heading_observability import SensorSample
from navigation.heading_reference_sensor import SOURCE, HeadingReference, SimulatedHeadingReference

MODEL = "ALARM_ONLY_HEADING_SHADOW_V1"
POSITION_MODEL = "ALARM_ONLY_HEADING_SHADOW_POSITION_SEED_V2"
CORRELATED_POSITION_MODEL = "ALARM_ONLY_HEADING_SHADOW_CORRELATED_POSITION_SEED_V3"
GUARDED_POSITION_MODEL = "ALARM_ONLY_HEADING_SHADOW_DELIVERED_POSITION_GUARD_V4"
REBUILD_POSITION_MODEL = "ALARM_ONLY_HEADING_SHADOW_EXPLICIT_REBUILD_V5"


def compute_heading_window(config, samples, reference_samples, start):
    """Pure sensor-only calculation; also the independent worker entry point."""
    rebased = tuple(
        replace(
            s,
            time_s=round(s.time_s - start, 9),
            interval_s=0.0 if index == 0 else s.interval_s,
            delta_velocity=None if index == 0 else s.delta_velocity,
            delta_angle=None if index == 0 else s.delta_angle,
        )
        for index, s in enumerate(samples)
    )
    references = {round(time - start, 9): yaw for time, yaw in reference_samples}
    started = perf_counter()
    blocks = preintegrate_gyro(rebased, config["window_s"], config["calibration"])
    if config["model"] in (
        CORRELATED_POSITION_MODEL,
        GUARDED_POSITION_MODEL,
        REBUILD_POSITION_MODEL,
    ):
        from navigation.heading_position_gls_seed import identify_correlated_seeded

        fit = identify_correlated_seeded(
            blocks, config["calibration"], config["decision"], references
        )
    elif config["model"] == POSITION_MODEL:
        from navigation.heading_position_seed import identify_seeded

        fit = identify_seeded(blocks, config["calibration"], config["decision"], references)
    else:
        fit = identify_gyro(blocks, config["calibration"], config["decision"], references)
    return fit, perf_counter() - started


class HeadingShadow:
    def __init__(self, config):
        fields = {
            "model",
            "primary_epoch",
            "reference_epoch",
            "window_s",
            "evaluation_period_s",
            "maximum_reference_age_s",
            "imu_period_s",
            "calibration",
            "decision",
        }
        if set(config) != fields or config["model"] not in (
            MODEL,
            POSITION_MODEL,
            CORRELATED_POSITION_MODEL,
            GUARDED_POSITION_MODEL,
            REBUILD_POSITION_MODEL,
        ):
            raise ValueError("Unknown alarm-only shadow configuration")
        for name in ("primary_epoch", "reference_epoch"):
            if not isinstance(config[name], str) or not config[name].strip():
                raise ValueError("Shadow source epochs must be explicit")
        if config["primary_epoch"] == config["reference_epoch"]:
            raise ValueError("Reference and primary must declare distinct source epochs")
        for name in ("window_s", "evaluation_period_s", "maximum_reference_age_s", "imu_period_s"):
            value = config[name]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid shadow timing")
        aid = config["calibration"]["sample_period_s"]
        for value in (config["window_s"], config["evaluation_period_s"]):
            if abs(value / aid - round(value / aid)) > 1e-8:
                raise ValueError("Shadow windows must align with actual aiding epochs")
        self.config = copy.deepcopy(config)
        self.samples, self.references = deque(), deque()
        self.last_time = self.last_reference_time = None
        self.record_origin_s = 0.0
        self.status, self.available = "WARMUP", False
        self.latched = False
        self.next_evaluation = config["window_s"]
        self.evaluations = self.alarms = self.maximum_buffered_samples = 0
        self.maximum_evaluation_wall_s = 0.0
        self.last_fit = None
        self.last_failure = None

    def fail(self, time_s, status, reason):
        if self.latched:
            return None
        self.latched, self.available, self.status = True, False, status
        self.last_failure = {
            "time_s": time_s,
            "status": status,
            "available": False,
            "reason": reason,
            "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
        }
        return self.last_failure

    def observe(self, packet, reference):
        if self.latched:
            return None
        try:
            return self._observe(packet, reference)
        except Exception as error:
            return self.fail(packet.imu.time_s, "UNAVAILABLE_PROCESSING_ERROR", repr(error))

    def _observe(self, packet, reference):
        t = packet.imu.time_s
        if self.last_time is None:
            if t != self.record_origin_s or packet.integrated_dt_s != 0:
                return self.fail(
                    t, "UNAVAILABLE_RAW_TIMELINE", "Fresh raw record must begin at zero"
                )
        elif abs(t - self.last_time - self.config["imu_period_s"]) > 1e-9:
            return self.fail(t, "UNAVAILABLE_RAW_TIMELINE", "Missing or repeated IMU packet")
        self.last_time = t
        if self.config["model"] in (GUARDED_POSITION_MODEL, REBUILD_POSITION_MODEL):
            aid = self.config["calibration"]["sample_period_s"]
            if abs(t / aid - round(t / aid)) < 1e-8 and packet.position is None:
                return self.fail(
                    t, "UNAVAILABLE_POSITION_AID", "Scheduled delivered position missing"
                )
            if packet.position is not None and (
                abs(packet.position.time_s - t) > 1e-9
                or packet.position.source != "SIMULATED_POSITION_FIX"
            ):
                return self.fail(
                    t,
                    "UNAVAILABLE_POSITION_TIMESTAMP_OR_SOURCE",
                    "Delivered position is not current",
                )
        if (
            packet.position is not None
            and (packet.position.time_s != t or packet.position.source != "SIMULATED_POSITION_FIX")
        ) or (
            packet.heading is not None
            and (packet.heading.time_s != t or packet.heading.source != "SIMULATED_HEADING_FIX")
        ):
            return self.fail(t, "UNAVAILABLE_RAW_TIMELINE", "Raw aiding source or epoch mismatch")
        if (
            packet.heading is not None
            and packet.heading.sensor_epoch != self.config["primary_epoch"]
        ):
            return self.fail(t, "UNAVAILABLE_PRIMARY_SOURCE", "Primary epoch missing or changed")
        if reference is not None:
            if (
                not isinstance(reference, HeadingReference)
                or reference.source != SOURCE
                or reference.sensor_epoch != self.config["reference_epoch"]
            ):
                return self.fail(
                    t, "UNAVAILABLE_REFERENCE_SOURCE", "Reference source or epoch changed"
                )
            if (
                reference.time_s > t + 1e-9
                or t - reference.time_s > self.config["maximum_reference_age_s"] + 1e-9
                or (
                    self.last_reference_time is not None
                    and reference.time_s <= self.last_reference_time
                )
            ):
                return self.fail(
                    t, "UNAVAILABLE_REFERENCE_TIMESTAMP", "Stale, future or repeated reference"
                )
            if abs(reference.time_s - t) > 1e-9:
                return self.fail(
                    t, "UNAVAILABLE_REFERENCE_TIMESTAMP", "Delayed fusion is not supported"
                )
            self.last_reference_time = reference.time_s
            self.references.append((reference.time_s, reference.yaw_rad))
        if (
            t - (self.last_reference_time if self.last_reference_time is not None else 0)
            > self.config["maximum_reference_age_s"] + 1e-9
        ):
            return self.fail(t, "UNAVAILABLE_REFERENCE_AGE", "Reference missing beyond maximum age")
        self.record_packet(packet)
        start = t - self.config["window_s"]
        while self.samples and self.samples[0].time_s < start - 1e-9:
            self.samples.popleft()
        while self.references and self.references[0][0] < start - 1e-9:
            self.references.popleft()
        self.maximum_buffered_samples = max(
            self.maximum_buffered_samples, self.buffered_samples_count()
        )
        if t < self.next_evaluation - 1e-9:
            return (
                {
                    "time_s": 0.0,
                    "status": "WARMUP",
                    "available": False,
                    "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
                }
                if t == self.record_origin_s
                else None
            )
        self.next_evaluation += self.config["evaluation_period_s"]
        return self.evaluate_window(t, start, tuple(self.samples), tuple(self.references))

    def record_packet(self, packet):
        self.record_sample(
            SensorSample(
                packet.imu.time_s,
                tuple(packet.imu.specific_force_body_mps2),
                None
                if packet.delta_velocity_body_mps is None
                else tuple(packet.delta_velocity_body_mps),
                None if packet.delta_angle_body_rad is None else tuple(packet.delta_angle_body_rad),
                packet.integrated_dt_s,
                tuple(packet.position.position_enu_m) if packet.position else None,
                packet.heading.yaw_rad if packet.heading else None,
            )
        )

    def buffered_samples_count(self):
        return len(self.samples)

    def record_sample(self, sample):
        self.samples.append(sample)

    def evaluate_window(self, t, start, samples, references):
        fit, elapsed = compute_heading_window(self.config, samples, references, start)
        return self.accept_window(t, start, fit, elapsed)

    def accept_window(self, t, start, fit, elapsed):
        self.maximum_evaluation_wall_s = max(self.maximum_evaluation_wall_s, elapsed)
        self.last_fit, self.evaluations = fit, self.evaluations + 1
        self.available = fit["status"] in {
            "LOCAL_LINEAR_DRIFT_EVIDENCE",
            "NO_DRIFT_EVIDENCE_IN_THIS_RECORD",
        }
        if fit["status"] == "LOCAL_LINEAR_DRIFT_EVIDENCE":
            self.status = "HEADING_DISAGREEMENT"
            self.alarms += 1
        elif self.available:
            self.status = "NO_CHANGE_EVIDENCE"
        else:
            self.status = "UNAVAILABLE_LOCAL_MODEL"
        return {
            "time_s": t,
            "window_start_s": start,
            "status": self.status,
            "available": self.available,
            "identification": fit,
            "evaluation_wall_s": elapsed,
            "interpretation": "RELATIVE_HEADING_CHANGE_REVIEW_BOTH_SOURCES",
            "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
        }

    def report(self):
        return {
            "status": self.status,
            "available": self.available,
            "latched": self.latched,
            "evaluations": self.evaluations,
            "alarms": self.alarms,
            "maximum_buffered_samples": self.maximum_buffered_samples,
            "maximum_evaluation_wall_s": self.maximum_evaluation_wall_s,
            "last_failure": self.last_failure,
            "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
        }


def validate_shadow(config, *, activate=False):
    if not {"sensor", "monitor"} <= set(config) or set(config) - {
        "sensor",
        "monitor",
        "execution",
        "logging",
        "rebuild_requests",
    }:
        raise ValueError("Shadow configuration requires sensor and monitor only")
    if "logging" in config:
        from navigation.heading_shadow_log import validate_logging

        validate_logging(config["logging"])
    sensor, monitor = SimulatedHeadingReference(config["sensor"]), HeadingShadow(config["monitor"])
    if monitor.config["model"] == REBUILD_POSITION_MODEL:
        from navigation.heading_shadow_rebuild import validate_rebuild_requests

        validate_rebuild_requests(config.get("rebuild_requests", []))
        from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL

        if config.get("execution", {}).get("model") != NUMERIC_ONLY_MODEL:
            raise ValueError("Explicit rebuild requires numeric-only owned execution")
    elif "rebuild_requests" in config:
        raise ValueError("Rebuild requests require the explicit rebuild model")
    if sensor.config["sensor_epoch"] != monitor.config["reference_epoch"]:
        raise ValueError("Reference sensor/observer epoch mismatch")
    if sensor.config["std_rad"] != monitor.config["calibration"]["reference_std_rad"]:
        raise ValueError("Reference sensor/observer variance mismatch")
    if sensor.config["period_s"] >= monitor.config["maximum_reference_age_s"]:
        raise ValueError("Reference period must be shorter than its maximum age")
    period = sensor.config["period_s"]
    aid = monitor.config["calibration"]["sample_period_s"]
    if abs(period / aid - round(period / aid)) > 1e-8:
        raise ValueError("Reference must align with existing aiding epochs")
    for value in (monitor.config["window_s"], monitor.config["evaluation_period_s"]):
        if abs(value / period - round(value / period)) > 1e-8:
            raise ValueError("Shadow evaluation windows must align with reference epochs")
    if "execution" in config:
        from navigation.heading_shadow_async import AsyncHeadingShadow, validate_execution

        validate_execution(config["execution"])
        if activate:
            if monitor.config["model"] == REBUILD_POSITION_MODEL:
                from navigation.heading_shadow_rebuild import RebuildableHeadingShadow

                monitor = RebuildableHeadingShadow(config["monitor"], config["execution"])
            else:
                monitor = AsyncHeadingShadow(config["monitor"], config["execution"])
    return sensor, monitor
