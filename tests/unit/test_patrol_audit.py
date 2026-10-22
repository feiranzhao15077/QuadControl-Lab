"""Reject display-rate substitutes and brief physical violations between display frames."""

import csv

import pytest

from tools.audit_patrol import physical_dwell_windows


def fixture(tmp_path, spike=False, decimated=False):
    fields = ["sim_time_s", "px", "py", "pz", "vx", "vy", "vz"]
    with (tmp_path / "samples.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        for i in range(1000, 4001, 20 if decimated else 1):
            writer.writerow(
                [i * 0.001, 0.04 if spike and i == 1001 else 0.0, 0.0, 2.5, 0.0, 0.0, 0.0]
            )
    # This display export omits the physical violation at 1.001 s.
    with (tmp_path / "trajectory.csv").open("w") as f:
        f.write("This file is deliberately not a valid full-state record.")
    windows = [
        {
            "start_s": 1.0,
            "end_s": 4.0,
            "target": [0.0, 0.0, 2.5],
            "physical_samples": 0,
            "maximum_physical_error_m": 0.0,
            "maximum_physical_speed_mps": 0.0,
        }
    ]
    return windows, {"position_tolerance_m": 0.03, "speed_tolerance_mps": 0.02}


def test_full_record_passes_and_decimated_record_is_rejected(tmp_path):
    windows, settings = fixture(tmp_path)
    physical_dwell_windows(tmp_path, windows, settings)
    assert windows[0]["physical_samples"] == 3001
    windows, settings = fixture(tmp_path, decimated=True)
    with pytest.raises(AssertionError):
        physical_dwell_windows(tmp_path, windows, settings)


def test_one_millisecond_excursion_between_display_frames_is_rejected(tmp_path):
    windows, settings = fixture(tmp_path, spike=True)
    with pytest.raises(AssertionError):
        physical_dwell_windows(tmp_path, windows, settings)
    assert windows[0]["maximum_physical_error_m"] == 0.04
