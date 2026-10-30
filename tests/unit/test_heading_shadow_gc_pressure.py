"""The diagnostic keeps a bounded cache and uses absolute ticks without GC edits."""

import gc
import threading

from tools.heading_shadow_gc_pressure import CyclePressure


def test_cyclic_pressure_caps_retention_and_keeps_gc_configuration(monkeypatch):
    active = threading.Event()
    active.set()
    pressure = CyclePressure({"period_s": 0.05, "retained_cycles": 5, "batch_size": 3}, active)
    clock = iter((0.0, 0.0, 0.05, 0.05, 0.10, 0.10, 0.15, 0.15))
    monkeypatch.setattr("tools.heading_shadow_gc_pressure.time.perf_counter", lambda: next(clock))
    sleeps = []
    before = gc.isenabled(), gc.get_threshold()

    def sleep(delay):
        sleeps.append(delay)
        if len(sleeps) == 4:
            pressure.stop.set()

    monkeypatch.setattr("tools.heading_shadow_gc_pressure.time.sleep", sleep)
    pressure.run()
    report = pressure.close()
    assert report["retained_cycles"] == 5 and report["batches"] == 3 and report["thread_reaped"]
    assert all(value[0] is value for value in pressure.cache)
    assert (gc.isenabled(), gc.get_threshold()) == before
