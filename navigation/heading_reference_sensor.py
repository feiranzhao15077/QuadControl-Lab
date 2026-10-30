"""Independent simulated yaw reference: the only truth-to-reference boundary."""

import math
from dataclasses import dataclass

import numpy as np

from core.contracts.navigation_measurement import timestamp
from estimation.navigation.filter import wrap

MODEL = "SIMULATED_INDEPENDENT_HEADING_REFERENCE_V1"
SOURCE = "SIMULATED_INDEPENDENT_HEADING_REFERENCE"


@dataclass(frozen=True, slots=True)
class HeadingReference:
    time_s: float
    yaw_rad: float
    sensor_epoch: str
    source: str = SOURCE

    def __post_init__(self):
        timestamp(self.time_s)
        if not math.isfinite(self.yaw_rad):
            raise ValueError("Reference yaw must be finite")
        if not isinstance(self.sensor_epoch, str) or not self.sensor_epoch.strip():
            raise ValueError("Reference epoch must be explicit")


class SimulatedHeadingReference:
    def __init__(self, config):
        fields = {
            "model",
            "seed",
            "period_s",
            "std_rad",
            "constant_offset_rad",
            "bias_rate_radps",
            "sensor_epoch",
            "fault",
        }
        if set(config) != fields or config["model"] != MODEL:
            raise ValueError("Unknown independent heading reference configuration")
        if type(config["seed"]) is not int or config["seed"] < 0:
            raise ValueError("Reference seed must be a nonnegative integer")
        for name in ("period_s", "std_rad", "constant_offset_rad", "bias_rate_radps"):
            if type(config[name]) not in (int, float) or not math.isfinite(config[name]):
                raise ValueError("Invalid reference numeric configuration")
        if config["period_s"] <= 0 or config["std_rad"] <= 0:
            raise ValueError("Reference period/noise must be positive")
        HeadingReference(0.0, 0.0, config["sensor_epoch"])
        fault = config["fault"]
        if fault is not None:
            if set(fault) != {"kind", "start_s"} or fault["kind"] not in {
                "DROPOUT",
                "STALE",
                "EPOCH_CHANGE",
            }:
                raise ValueError("Unknown reference fault")
            if (
                type(fault["start_s"]) not in (int, float)
                or not math.isfinite(fault["start_s"])
                or fault["start_s"] < 0.4
            ):
                raise ValueError("Invalid reference fault start")
        self.config = dict(config)
        self.fault = dict(fault) if fault else None
        self.rng = np.random.Generator(np.random.PCG64(config["seed"]))
        self.last_delivery_time = None

    def sample(self, time_s, ideal_yaw):
        timestamp(time_s)
        if self.last_delivery_time is not None and time_s <= self.last_delivery_time:
            raise ValueError("Reference sampling requires increasing delivery times")
        self.last_delivery_time = time_s
        phase = time_s / self.config["period_s"]
        if abs(phase - round(phase)) > 1e-8:
            return None, None
        noise = float(self.rng.normal(0.0, self.config["std_rad"]))
        angle = wrap(
            ideal_yaw
            + self.config["constant_offset_rad"]
            + self.config["bias_rate_radps"] * time_s
            + noise
        )
        active = self.fault is not None and time_s >= self.fault["start_s"] - 1e-12
        kind = self.fault["kind"] if active else None
        sample_time = time_s - 0.4 if kind == "STALE" else time_s
        epoch = (
            "UNEXPECTED_REFERENCE_EPOCH" if kind == "EPOCH_CHANGE" else self.config["sensor_epoch"]
        )
        fix = None if kind == "DROPOUT" else HeadingReference(sample_time, angle, epoch)
        return fix, {
            "delivery_time_s": time_s,
            "measurement_time_s": sample_time,
            "heading_rad": angle,
            "sensor_epoch": epoch,
            "source": SOURCE,
            "delivered": fix is not None,
            "fault_audit_only": kind,
            "noise_audit_only_rad": noise,
            "model": MODEL,
        }
