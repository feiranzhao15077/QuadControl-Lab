"""Synthetic sensor algebra and owned-process Windows memory instrumentation."""

import ctypes
import math
import os
import threading
import time

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix


class AnalyticPackets:
    """Fixed-yaw, midpoint sinusoidal acceleration; no vehicle dynamics or control."""

    def __init__(self, config, calibration, epoch):
        self.config, self.calibration, self.epoch = config, calibration, epoch
        self.rng = np.random.Generator(np.random.PCG64(config["seed"]))
        self.position, self.velocity = np.zeros(3), np.zeros(3)
        self.index = 0

    def next(self):
        cfg, noise = self.config, self.calibration
        index, dt = self.index, cfg["imu_period_s"]
        t = round(index * dt, 9)
        acceleration = np.zeros(3)
        acceleration[:2] = cfg["amplitude_mps2"] * np.sin(
            np.asarray(cfg["angular_frequencies_radps"]) * (t - dt / 2)
        )
        if index:
            self.position += self.velocity * dt + acceleration * dt**2 / 2
            self.velocity += acceleration * dt
        force = acceleration.copy() if index else np.zeros(3)
        force[2] += noise["gravity_mps2"]
        force += self.rng.normal(0, noise["accel_density"] / math.sqrt(dt), 3)
        omega = self.rng.normal(0, noise["gyro_density"] / math.sqrt(dt), 3)
        position = heading = None
        if index % round(noise["sample_period_s"] / dt) == 0:
            position = PositionFix(
                t, self.position + self.rng.normal(0, noise["position_std_m"], 3)
            )
            heading = HeadingFix(
                t,
                cfg["primary_bias_rad"] + self.rng.normal(0, cfg["primary_white_std_rad"]),
                sensor_epoch=self.epoch,
            )
        self.index += 1
        return NavigationMeasurements(
            ImuMeasurement(t, omega, force),
            position,
            heading,
            integrated_dt_s=dt if index else 0.0,
            delta_velocity_body_mps=force * dt if index else None,
            delta_angle_body_rad=omega * dt if index else None,
        )


def packet_values(packet):
    """Canonical float64 stream digest: gyro plus the packed ring's 16 columns."""
    row = np.zeros(19, dtype="<f8")
    row[:3] = packet.imu.angular_velocity_body_radps
    row[3] = packet.imu.time_s
    row[4:7] = packet.imu.specific_force_body_mps2
    if packet.delta_velocity_body_mps is not None:
        row[7:10] = packet.delta_velocity_body_mps
        row[18] += 1
    if packet.delta_angle_body_rad is not None:
        row[10:13] = packet.delta_angle_body_rad
        row[18] += 2
    row[13] = packet.integrated_dt_s
    if packet.position is not None:
        row[14:17] = packet.position.position_enu_m
        row[18] += 4
    if packet.heading is not None:
        row[17] = packet.heading.yaw_rad
        row[18] += 8
    return row


class AllocationLoad:
    """Bounded batch of unreachable self cycles; uses the normal collector only."""

    def __init__(self, batch_size, period_s, *, schedule="RELATIVE_EVENT_WAIT_V1"):
        if schedule not in {"RELATIVE_EVENT_WAIT_V1", "ABSOLUTE_SLEEP_V2"}:
            raise ValueError("Unknown allocation schedule")
        self.batch_size, self.period_s = batch_size, period_s
        self.schedule, self.missed_ticks = schedule, 0
        self.active, self.stop = threading.Event(), threading.Event()
        self.batches = 0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        if self.schedule == "ABSOLUTE_SLEEP_V2":
            return self.run_absolute()
        while not self.stop.wait(self.period_s):
            if self.active.is_set():
                for _ in range(self.batch_size):
                    value = []
                    value.append(value)
                self.batches += 1

    def run_absolute(self):
        deadline = time.perf_counter() + self.period_s
        while not self.stop.is_set():
            remaining = deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            if self.stop.is_set():
                return
            if self.active.is_set():
                for _ in range(self.batch_size):
                    value = []
                    value.append(value)
                self.batches += 1
            deadline += self.period_s
            # Do not turn an OS scheduling stall into a burst of allocation work.
            now = time.perf_counter()
            if deadline < now:
                missed = math.floor((now - deadline) / self.period_s) + 1
                self.missed_ticks += missed
                deadline += missed * self.period_s

    def close(self):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=1.0)
        return not self.thread.is_alive()


class MemoryCounters(ctypes.Structure):
    # https://learn.microsoft.com/windows/win32/api/psapi/ns-psapi-process_memory_counters_ex
    _fields_ = [("cb", ctypes.c_uint32), ("PageFaultCount", ctypes.c_uint32)] + [
        (name, ctypes.c_size_t)
        for name in (
            "PeakWorkingSetSize",
            "WorkingSetSize",
            "QuotaPeakPagedPoolUsage",
            "QuotaPagedPoolUsage",
            "QuotaPeakNonPagedPoolUsage",
            "QuotaNonPagedPoolUsage",
            "PagefileUsage",
            "PeakPagefileUsage",
            "PrivateUsage",
        )
    ]


class WindowsMemory:
    def __init__(self, pids):
        if os.name != "nt":
            raise RuntimeError("This frozen memory protocol requires Windows")
        self.kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        self.psapi = ctypes.WinDLL("psapi", use_last_error=True)
        self.kernel.OpenProcess.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32]
        self.kernel.OpenProcess.restype = ctypes.c_void_p
        self.kernel.CloseHandle.argtypes = [ctypes.c_void_p]
        self.kernel.CloseHandle.restype = ctypes.c_int
        self.psapi.GetProcessMemoryInfo.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(MemoryCounters),
            ctypes.c_uint32,
        ]
        self.psapi.GetProcessMemoryInfo.restype = ctypes.c_int
        self.handles = []
        try:
            for pid in pids:
                handle = self.kernel.OpenProcess(0x0400 | 0x0010, 0, pid)
                if not handle:
                    raise ctypes.WinError(ctypes.get_last_error())
                self.handles.append(handle)
        except Exception:
            self.close()
            raise

    def sample(self):
        values = []
        for handle in self.handles:
            counters = MemoryCounters()
            counters.cb = ctypes.sizeof(counters)
            if not self.psapi.GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb):
                raise ctypes.WinError(ctypes.get_last_error())
            values.extend((int(counters.WorkingSetSize), int(counters.PrivateUsage)))
        return values

    def close(self):
        for handle in self.handles:
            self.kernel.CloseHandle(handle)
        self.handles.clear()
