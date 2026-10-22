"""Noise units, packet consistency, provenance and unchanged safety limits."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from navigation.acceptance_v2 import configuration as original_configuration
from navigation.measurement_noise import WhiteMeasurementNoise
from navigation.noise_development import SPEC, configuration


def config(**overrides):
    return {
        "model": "INDEPENDENT_GAUSSIAN_WHITE_V1",
        "seed": 42,
        "gyro_density": 0.0001,
        "accel_density": 0.002,
        "position_std_m": 0.02,
        **overrides,
    }


def packet(t=0.0, dt=0.0, fix=True):
    return NavigationMeasurements(
        ImuMeasurement(t, np.array([0.01, -0.02, 0.03]), np.array([0.2, -0.3, 9.80665])),
        PositionFix(t, np.array([1.0, 2.0, 3.0])) if fix else None,
        HeadingFix(t, 0.4),
        dt,
        np.array([0.2, -0.3, 9.80665]) * dt if dt else None,
        np.array([0.01, -0.02, 0.03]) * dt if dt else None,
    )


def test_sample_and_integrated_errors_share_one_draw_without_mutating_input():
    noise = WhiteMeasurementNoise(config(), 0.005)
    first = packet()
    original = first.imu.specific_force_body_mps2.tobytes()
    measured, _ = noise.apply(first)
    assert first.imu.specific_force_body_mps2.tobytes() == original
    assert measured.heading is first.heading and measured.integrated_dt_s == 0
    second = packet(0.005, 0.005)
    measured, record = noise.apply(second)
    assert np.allclose(
        measured.delta_velocity_body_mps - second.delta_velocity_body_mps,
        (measured.imu.specific_force_body_mps2 - second.imu.specific_force_body_mps2) * 0.005,
        atol=1e-17,
    )
    assert np.allclose(
        measured.delta_angle_body_rad - second.delta_angle_body_rad,
        np.array(record["gyro_error_radps"]) * 0.005,
        atol=1e-18,
    )
    assert measured.position.source == second.position.source


def test_density_scaling_is_inverse_sqrt_for_samples_sqrt_for_deltas():
    a, b = WhiteMeasurementNoise(config(), 0.005), WhiteMeasurementNoise(config(), 0.02)
    _, ra = a.apply(packet())
    _, rb = b.apply(packet())
    assert np.array_equal(np.array(ra["gyro_error_radps"]), np.array(rb["gyro_error_radps"]) * 2)
    assert np.allclose(
        np.array(ra["accel_error_mps2"]) * 0.005 * 2,
        np.array(rb["accel_error_mps2"]) * 0.02,
        atol=1e-18,
    )


def test_zero_noise_preserves_the_identical_packet():
    p = packet()
    measured, _ = WhiteMeasurementNoise(
        config(gyro_density=0.0, accel_density=0.0, position_std_m=0.0), 0.005
    ).apply(p)
    assert measured is p


def test_seed_repeatability_separate_channels_and_no_clipping():
    a, b = WhiteMeasurementNoise(config(), 0.005), WhiteMeasurementNoise(config(), 0.005)
    _, ra = a.apply(packet(fix=False))
    _, rb = b.apply(packet(fix=True))
    assert ra["gyro_error_radps"] == rb["gyro_error_radps"]
    _, ra = a.apply(packet(0.005, 0.005))
    _, rb = b.apply(packet(0.005, 0.005, fix=False))
    assert ra["gyro_error_radps"] == rb["gyro_error_radps"]
    c = WhiteMeasurementNoise(config(position_std_m=0.0), 0.005)
    _, rc = c.apply(packet())
    d = WhiteMeasurementNoise(config(position_std_m=10.0), 0.005)
    _, rd = d.apply(packet())
    assert rc["gyro_error_radps"] == rd["gyro_error_radps"]
    assert max(abs(v) for v in rd["position_error_m"]) > 0.05


@pytest.mark.parametrize(
    "field,value",
    [
        ("gyro_density", -1.0),
        ("position_std_m", float("nan")),
        ("accel_density", float("inf")),
        ("seed", True),
        ("seed", -1),
        ("model", "other"),
    ],
)
def test_invalid_noise_configuration_rejected(field, value):
    with pytest.raises(ValueError):
        WhiteMeasurementNoise(config(**{field: value}), 0.005)


def test_timestamp_window_rejected():
    noise = WhiteMeasurementNoise(config(), 0.005)
    noise.apply(packet())
    with pytest.raises(ValueError, match="window"):
        noise.apply(packet(0.01, 0.005))


def test_noise_does_not_relabel_invalid_position_source():
    p = packet()
    p = replace(p, position=PositionFix(0.0, p.position.position_enu_m, source="INVALID"))
    measured, _ = WhiteMeasurementNoise(config(), 0.005).apply(p)
    assert measured.position.source == "INVALID"


def test_empirical_variance_mean_and_cross_channel_independence():
    model = WhiteMeasurementNoise(config(), 0.005)
    values = []
    for i in range(12000):
        _, r = model.apply(packet(i * 0.005, 0.005 if i else 0.0))
        values.append([*r["gyro_error_radps"], *r["accel_error_mps2"], *r["position_error_m"]])
    scales = np.array([0.0001 / np.sqrt(0.005)] * 3 + [0.002 / np.sqrt(0.005)] * 3 + [0.02] * 3)
    normalized = np.array(values) / scales
    assert np.max(abs(normalized.mean(axis=0))) < 0.04
    assert np.max(abs(normalized.var(axis=0) - 1.0)) < 0.045
    correlation = np.corrcoef(normalized.T) - np.eye(9)
    assert np.max(abs(correlation)) < 0.04


def test_full_task_catalog_preserves_original_maps_speed_and_thresholds():
    spec = json.loads(SPEC.read_text())
    assert len(spec["tasks"]) == 12 and len({r["id"] for r in spec["tasks"]}) == 12
    for task in spec["tasks"]:
        _, _, protocol, case = configuration(task["id"])
        _, _, prior, expected_case = original_configuration(task["base_case_id"])
        assert case == expected_case
        for key in ("sensor", "navigation", "flight_gate_overrides", "reference_limit_overrides"):
            assert protocol[key] == prior[key]
    root = Path(__file__).resolve().parents[2]
    base = json.loads((root / "configs/autonomy/phase3_estimated_navigation.json").read_text())
    assert base["gates"]["estimate_position_max_m"] == 0.05
    assert base["estimator"]["position_nis_limit"] == 16.27
