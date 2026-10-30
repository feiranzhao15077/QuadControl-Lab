"""Explicit bounded cyclic-cache diagnostic, kept outside production modules."""

import gc
import json
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from navigation.heading_shadow_log import logger_loop
from tools.heading_shadow_timing import GCTimings


class CyclePressure:
    def __init__(self, config, active):
        self.config, self.active = config, active
        self.cache = deque(maxlen=config["retained_cycles"])
        self.stop = threading.Event()
        self.batches = self.skipped = 0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        period = self.config["period_s"]
        deadline = time.perf_counter() + period
        while not self.stop.is_set():
            remaining = deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            if self.stop.is_set():
                return
            if self.active.is_set():
                for _ in range(self.config["batch_size"]):
                    value = []
                    value.append(value)
                    self.cache.append(value)
                self.batches += 1
            deadline += period
            now = time.perf_counter()
            if deadline < now:
                skipped = int((now - deadline) // period) + 1
                self.skipped += skipped
                deadline += skipped * period

    def close(self):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=1.0)
        return {
            "batches": self.batches,
            "skipped_ticks": self.skipped,
            "retained_cycles": len(self.cache),
            "thread_reaped": not self.thread.is_alive(),
        }


def pressured_logger(*args, pressure_config, active):
    folder = Path(args[-2])
    capture = GCTimings(pressure_config["gc_capacity"])
    pressure = CyclePressure(pressure_config, active)
    thresholds = gc.get_threshold()
    before = gc.get_stats()
    gc.callbacks.append(capture.callback)
    pressure.thread.start()
    try:
        logger_loop(*args)
    finally:
        report = pressure.close()
        gc.callbacks.remove(capture.callback)
        report.update(
            gc_enabled=gc.isenabled(),
            gc_thresholds_unchanged=thresholds == gc.get_threshold(),
            gc_overflow=capture.overflow,
            gc_stats_before=before,
            gc_stats_after=gc.get_stats(),
        )
        np.save(folder / "logger-gc.npy", capture.data[: capture.count])
        (folder / "logger-pressure.json").write_text(
            json.dumps(report, indent=2) + "\n", encoding="utf-8"
        )
