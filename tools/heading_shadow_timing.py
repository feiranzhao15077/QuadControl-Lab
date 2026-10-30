"""Timing wrapper that never retains its measured method owner cyclically."""

import time
import weakref

import numpy as np


class TimedWeakCall:
    def __init__(self, timed_call, stage, method):
        self.timed_call, self.stage = timed_call, stage
        self.method = weakref.WeakMethod(method)

    def __call__(self, *args):
        method = self.method()
        if method is None:
            raise RuntimeError("Measured method owner has already been released")
        return self.timed_call(self.stage, method, *args)


class NumericTimings:
    """Fixed-capacity timing capture; no per-call retained dictionaries."""

    stages = (
        "complete_callback",
        "observer",
        "reference_sample",
        "reference_write",
        "reference_flush",
        "shadow_write",
        "shadow_flush",
    )

    def __init__(self, capacity):
        self.time_s = 0.0
        self.count = 0
        self.pickles = []
        self.data = np.empty(
            capacity,
            dtype=[
                ("time_s", "f8"),
                ("stage", "i8"),
                ("started_ns", "i8"),
                ("elapsed_ns", "i8"),
                ("cpu_ns", "i8"),
            ],
        )
        self.stage_ids = {name: index for index, name in enumerate(self.stages)}

    def record(self, stage, started, elapsed, cpu):
        if self.count >= len(self.data):
            raise RuntimeError("Declared numeric timing capacity exceeded")
        self.data[self.count] = (self.time_s, self.stage_ids[stage], started, elapsed, cpu)
        self.count += 1

    def call(self, stage, function, *args):
        started, cpu = time.perf_counter_ns(), time.thread_time_ns()
        try:
            return function(*args)
        finally:
            self.record(
                stage, started, time.perf_counter_ns() - started, time.thread_time_ns() - cpu
            )

    def summary(self):
        rows = self.data[: self.count]
        result = {}
        for name, index in self.stage_ids.items():
            selected = rows[rows["stage"] == index]
            if not len(selected):
                continue
            values = selected["elapsed_ns"] / 1e6
            result[name] = {
                "count": len(values),
                "p50_ms": float(np.quantile(values, 0.5)),
                "p99_ms": float(np.quantile(values, 0.99)),
                "maximum_ms": float(values.max()),
                "maximum_cpu_ms": float(selected["cpu_ns"].max() / 1e6),
            }
        return result

    def top_callbacks(self):
        rows = self.data[: self.count]
        rows = rows[rows["stage"] == self.stage_ids["complete_callback"]]
        indices = np.argsort(-rows["elapsed_ns"], kind="stable")[:10]
        return [
            {
                "time_s": float(rows[i]["time_s"]),
                "stage": "complete_callback",
                "started_ns": int(rows[i]["started_ns"]),
                "elapsed_ns": int(rows[i]["elapsed_ns"]),
                "cpu_ns": int(rows[i]["cpu_ns"]),
            }
            for i in indices
        ]


class GCTimings:
    """Sparse bounded GC intervals; does not disable or retune the collector."""

    def __init__(self, capacity):
        self.data = np.zeros((capacity, 4), dtype=np.int64)
        self.active = [0, 0, 0]
        self.count = 0
        self.overflow = False

    def callback(self, phase, info):
        generation = info["generation"]
        if not 0 <= generation < 3:
            self.overflow = True
            return
        if phase == "start":
            self.active[generation] = time.perf_counter_ns()
        elif self.count < len(self.data):
            self.data[self.count] = (
                self.active[generation],
                time.perf_counter_ns(),
                generation,
                info["collected"],
            )
            self.count += 1
        else:
            self.overflow = True

    def intervals(self):
        return [
            {
                "started_ns": int(a),
                "ended_ns": int(b),
                "generation": int(g),
                "collected": int(c),
                "duration_ms": float((b - a) / 1e6),
            }
            for a, b, g, c in self.data[: self.count]
        ]
