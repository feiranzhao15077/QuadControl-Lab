"""Stress fixture, memory accounting, phase statistics and result provenance."""

import copy
import os
import time

import numpy as np
import pytest

from tests.unit.test_heading_shadow import settings
from tools.accept_heading_shadow_stress import audit_events, duration_summary
from tools.heading_shadow_stress_support import (
    AllocationLoad,
    AnalyticPackets,
    WindowsMemory,
    packet_values,
)
from tools.heading_shadow_timing import NumericTimings
from tools.study_heading_observability import analytic_fixture


def fixture():
    return {
        "seed": 20261030601,
        "imu_period_s": 0.005,
        "amplitude_mps2": 0.8,
        "angular_frequencies_radps": [1.0, 1.4],
        "primary_bias_rad": 0.003,
        "primary_white_std_rad": 0.001,
    }


def test_streaming_fixture_seed_cadence_and_canonical_packet_fields():
    cfg = settings()["monitor"]["calibration"]
    streams = [AnalyticPackets(fixture(), cfg, "primary") for _ in range(2)]
    for index in range(1001):
        a, b = [stream.next() for stream in streams]
        assert packet_values(a).tobytes() == packet_values(b).tobytes()
        row = packet_values(a)
        assert a.imu.time_s == round(index * 0.005, 9)
        assert (a.heading is not None) == (index % 10 == 0)
        assert row[18] == (12 if index == 0 else 15 if index % 10 == 0 else 3)
        np.testing.assert_array_equal(row[:3], a.imu.angular_velocity_body_radps)
        if index:
            np.testing.assert_array_equal(row[7:10], a.delta_velocity_body_mps)
        if a.heading:
            assert row[17] == a.heading.yaw_rad
            np.testing.assert_array_equal(row[14:17], a.position.position_enu_m)
    assert streams[0].index == 1001


def test_zero_noise_fixture_matches_existing_midpoint_sensor_algebra():
    cfg = copy.deepcopy(settings()["monitor"]["calibration"])
    cfg.update(accel_density=0.0, gyro_density=0.0, position_std_m=0.0)
    local = fixture()
    local["primary_white_std_rad"] = 0.0
    stream = AnalyticPackets(local, cfg, "primary")
    old = analytic_fixture(
        {
            "calibration": cfg,
            "fixtures": {
                "interval_s": 0.005,
                "duration_s": 0.2,
                "true_initial_yaw_rad": 0.0,
                "bias_rad": 0.003,
                "angular_frequencies_radps": [1.0, 1.4],
            },
        },
        amplitude=0.8,
        seed=1,
        noise=False,
    )
    for original in old:
        packet = stream.next()
        np.testing.assert_allclose(packet.imu.specific_force_body_mps2, original.force, atol=1e-14)
        if packet.position:
            np.testing.assert_allclose(
                packet.position.position_enu_m, original.position, atol=1e-14
            )
            assert packet.heading.yaw_rad == pytest.approx(original.heading)


def test_phase_statistics_are_half_open_and_keep_target_exceedances():
    timing = NumericTimings(4)
    for t, duration in ((0.0, 1), (1.0, 6), (2.0, 8), (3.0, 2)):
        timing.time_s = t
        timing.record("complete_callback", 100, duration * 1_000_000, 0)
    result = duration_summary(timing, 1.0, 3.0, 5.0)
    assert result == {
        "count": 2,
        "p50_ms": 7.0,
        "p99_ms": 7.98,
        "maximum_ms": 8.0,
        "over_target_count": 2,
    }
    assert duration_summary(timing, 4.0, 5.0, 5.0) == {"count": 0}


@pytest.mark.parametrize("bad", ["pid", "window", "age", "epoch", "generation", "postfault"])
def test_stress_audit_rejects_forged_or_expired_or_postfault_acceptance(bad):
    cfg = settings()
    cfg["execution"] = {"maximum_result_age_s": 4.0}
    event = {
        "event": "RESULT_ACCEPTED",
        "status": "NO_CHANGE_EVIDENCE",
        "time_s": 21.0,
        "result_age_s": 1.0,
        "worker_pid": 123,
        "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
        "metadata": {
            "job_id": 1,
            "generation": 0,
            "window_start_s": 0.0,
            "window_end_s": 20.0,
            "primary_epoch": "primary",
            "reference_epoch": "reference",
            "actor_pid": 1,
        },
    }
    assert audit_events([event], cfg, 540.0, 123)["fresh_identity"]
    if bad == "pid":
        event["worker_pid"] = 99
    elif bad == "window":
        event["metadata"]["window_start_s"] = 1.0
    elif bad == "age":
        event.update(time_s=25.0, result_age_s=5.0)
    elif bad == "epoch":
        event["metadata"]["reference_epoch"] = "wrong"
    elif bad == "generation":
        event["metadata"]["generation"] = 1
    else:
        event.update(time_s=541.0)
        event["metadata"].update(window_start_s=520.0, window_end_s=540.0)
    result = audit_events([event], cfg, 540.0, 123)
    assert not (result["fresh_identity"] and result["no_acceptance_after_source_fault"])


def test_load_can_close_before_start_without_masking_setup_failures():
    load = AllocationLoad(1, 0.05)
    assert load.close() and load.batches == 0


def test_absolute_load_reaches_declared_minimum_rate_and_stops_cleanly():
    load = AllocationLoad(128, 0.05, schedule="ABSOLUTE_SLEEP_V2")
    load.active.set()
    started = time.perf_counter()
    load.thread.start()
    try:
        time.sleep(1.1)
    finally:
        assert load.close()
    elapsed = time.perf_counter() - started
    assert load.batches >= 20
    assert load.batches <= int(elapsed / 0.05) + 1
    assert load.missed_ticks >= 0


def test_absolute_load_skips_missed_deadlines_without_allocation_burst(monkeypatch):
    load = AllocationLoad(1, 0.05, schedule="ABSOLUTE_SLEEP_V2")
    load.active.set()
    ticks = iter((0.0, 0.0, 0.18, 0.18))
    sleeps = []
    monkeypatch.setattr(
        "tools.heading_shadow_stress_support.time.perf_counter", lambda: next(ticks)
    )

    def simulated_sleep(delay):
        sleeps.append(delay)
        if len(sleeps) == 2:
            load.stop.set()

    monkeypatch.setattr("tools.heading_shadow_stress_support.time.sleep", simulated_sleep)
    load.run_absolute()
    assert sleeps == pytest.approx([0.05, 0.02])
    assert load.batches == 1 and load.missed_ticks == 2


@pytest.mark.skipif(os.name != "nt", reason="Windows memory instrumentation")
def test_owned_process_memory_reads_both_metrics_and_releases_handles():
    memory = WindowsMemory([os.getpid()])
    try:
        rss, private = memory.sample()
        assert rss > 0 and private > 0
    finally:
        memory.close()
    assert memory.handles == []
