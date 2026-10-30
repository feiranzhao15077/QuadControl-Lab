"""Opt-in heading-fix noise and fixed bias at the simulated measurement boundary."""

import math
from dataclasses import replace

import numpy as np

MODEL = "SEEDED_HEADING_NOISE_FIXED_BIAS_V1"
STEP_MODEL = "SEEDED_HEADING_NOISE_BIAS_CHANGE_V1"
RAMP_MODEL = "SEEDED_HEADING_NOISE_LINEAR_BIAS_V1"


class HeadingPerturbation:
    """No plant handle or calibration feedback; one independent RNG per source.

    The same final fix is consumed by primary and shadow position filters.
    Logged ideal heading is audit-only and never attached to the estimator packet.
    """

    def __init__(self, config):
        fields = {"model", "seed", "std_rad", "bias_rad", "start_s"}
        if config.get("model") == STEP_MODEL:
            fields |= {"change_s", "bias_change_rad"}
        if config.get("model") == RAMP_MODEL:
            fields |= {"bias_rate_radps"}
        if set(config) != fields or config["model"] not in (MODEL, STEP_MODEL, RAMP_MODEL):
            raise ValueError("Unknown heading perturbation model or fields")
        if type(config["seed"]) is not int or config["seed"] < 0:
            raise ValueError("Heading seed must be a nonnegative integer")
        for key in ("std_rad", "bias_rad", "start_s"):
            v = config[key]
            if isinstance(v, bool) or not math.isfinite(v) or (key != "bias_rad" and v < 0):
                raise ValueError(f"Invalid heading perturbation field: {key}")
        if config["model"] == STEP_MODEL:
            for key in ("change_s", "bias_change_rad"):
                value = config[key]
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f"Invalid heading perturbation field: {key}")
            if config["change_s"] <= config["start_s"]:
                raise ValueError("Heading bias change must follow source start")
        if config["model"] == RAMP_MODEL:
            value = config["bias_rate_radps"]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("Invalid heading bias rate")
        self.config = dict(config)
        self.rng = np.random.Generator(np.random.PCG64(config["seed"]))
        self.last_time = None

    def apply(self, packet):
        if packet.heading is None:
            return packet, None
        fix = packet.heading
        if self.last_time is not None and fix.time_s <= self.last_time:
            raise ValueError("Heading perturbation requires increasing fix times")
        self.last_time = fix.time_s
        active = fix.time_s >= self.config["start_s"] - 1e-12
        noise = (
            float(self.rng.standard_normal() * self.config["std_rad"])
            if active and self.config["std_rad"]
            else 0.0
        )
        bias = self.config["bias_rad"] if active else 0.0
        if active and self.config["model"] == RAMP_MODEL:
            bias += self.config["bias_rate_radps"] * (fix.time_s-self.config["start_s"])
        changed = (
            self.config["model"] == STEP_MODEL
            and fix.time_s >= self.config["change_s"] - 1e-12
        )
        if changed:
            bias += self.config["bias_change_rad"]
        # Preserve every historical float bit when this component is zero/inactive.
        if noise == 0 and bias == 0:
            result = packet
        else:
            angle = fix.yaw_rad + noise + bias
            heading = replace(fix, yaw_rad=math.atan2(math.sin(angle), math.cos(angle)))
            result = replace(packet, heading=heading)
        return result, {
            "time_s": fix.time_s,
            "source": fix.source,
            "active": active,
            "ideal_heading_audit_only_rad": fix.yaw_rad,
            "noise_rad": noise,
            "applied_bias_rad": bias,
            "heading_fix_rad": result.heading.yaw_rad,
            "model": self.config["model"],
            **({"bias_changed": changed} if self.config["model"] == STEP_MODEL else {}),
        }
