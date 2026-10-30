"""Explicit simulated heading-source metadata, independent of calibration lookup.

This is a transport identity assertion, not cryptographic device authentication.
No physical state, calibration certificate or heading value enters this source.
"""

import math
from dataclasses import replace

MODEL = "SIMULATED_HEADING_EPOCH_SOURCE_V1"


class SimulatedHeadingSource:
    def __init__(self, config):
        if set(config) != {"model", "initial_epoch", "changes"} or config["model"] != MODEL:
            raise ValueError("Unknown heading source configuration")
        epoch = config["initial_epoch"]
        if not isinstance(epoch, str) or not epoch.strip():
            raise ValueError("Heading source requires an explicit initial epoch")
        if not isinstance(config["changes"], list):
            raise ValueError("Heading source changes must be a list")
        self.initial_epoch = epoch
        self.changes = []
        previous = 0.0
        for change in config["changes"]:
            if not isinstance(change, dict) or set(change) != {"time_s", "epoch"}:
                raise ValueError("Invalid heading source change")
            time_s, epoch = change["time_s"], change["epoch"]
            if type(time_s) not in (int, float) or not math.isfinite(time_s) or time_s <= previous:
                raise ValueError("Heading source change times must strictly increase after zero")
            if epoch is not None and (not isinstance(epoch, str) or not epoch.strip()):
                raise ValueError("Invalid changed heading epoch")
            self.changes.append((float(time_s), epoch))
            previous = time_s
        self.last_time = None

    def apply(self, fix):
        if self.last_time is not None and fix.time_s <= self.last_time:
            raise ValueError("Heading source requires increasing timestamps")
        self.last_time = fix.time_s
        epoch = self.initial_epoch
        for time_s, changed in self.changes:
            if fix.time_s >= time_s - 1e-12:
                epoch = changed
        return replace(fix, sensor_epoch=epoch), {
            "time_s": fix.time_s,
            "sensor_epoch": epoch,
            "model": MODEL,
        }
