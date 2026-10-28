"""Heading source isolation, zero-model identity and strict shared-fault rejection."""

import json
import math
from dataclasses import replace

import numpy as np
import pytest

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from estimation.navigation.filter import AidedInertialEstimator, NavigationEstimateRejected
from navigation.heading_development import ROOT, SPEC, configuration
from navigation.heading_perturbation import MODEL, HeadingPerturbation
from navigation.measurement_noise import WhiteMeasurementNoise
from navigation.recovery_independent import configuration as baseline_configuration


def config(**kwargs):
    return {
        "model": MODEL,
        "seed": 42,
        "std_rad": 0.001,
        "bias_rad": 0.003,
        "start_s": 0.0,
        **kwargs,
    }


def packet(t=0.0, heading=0.4):
    return NavigationMeasurements(
        ImuMeasurement(t, np.zeros(3), np.array([0.0, 0.0, 9.80665])),
        PositionFix(t, np.array([1.0, 2.0, 0.12])),
        HeadingFix(t, heading),
        integrated_dt_s=0.005 if t else 0.0,
        delta_velocity_body_mps=np.array([0.0, 0.0, 9.80665]) * 0.005 if t else None,
        delta_angle_body_rad=np.zeros(3) if t else None,
    )


def test_zero_and_not_yet_active_are_exact_packet_identities():
    p = packet()
    measured, r = HeadingPerturbation(config(std_rad=0.0, bias_rad=0.0)).apply(p)
    assert measured is p and r["noise_rad"] == r["applied_bias_rad"] == 0.0
    measured, r = HeadingPerturbation(config(start_s=20.0)).apply(p)
    assert measured is p and not r["active"]
    p = replace(p, heading=None)
    assert HeadingPerturbation(config()).apply(p) == (p, None)


def test_seed_draw_wrap_and_fix_only_mutation():
    h = HeadingPerturbation(config(bias_rad=0.02))
    p = packet(heading=math.pi - 0.001)
    measured, _ = h.apply(p)
    draw = np.random.Generator(np.random.PCG64(42)).standard_normal() * 0.001
    expected = math.atan2(
        math.sin(p.heading.yaw_rad + draw + 0.02), math.cos(p.heading.yaw_rad + draw + 0.02)
    )
    assert measured.heading.yaw_rad == expected and -math.pi <= expected < math.pi
    assert measured.imu is p.imu and measured.position is p.position
    assert measured.delta_velocity_body_mps is p.delta_velocity_body_mps
    assert measured.heading.source == p.heading.source
    assert p.heading.yaw_rad == math.pi - 0.001
    with pytest.raises(ValueError, match="increasing"):
        h.apply(p)


def test_heading_channel_cannot_change_existing_imu_or_position_rng_streams():
    _, _, p, _, _ = configuration("heading_upper")
    a, b = (
        WhiteMeasurementNoise(p["measurement_noise"], 0.005),
        WhiteMeasurementNoise(p["measurement_noise"], 0.005),
    )
    h = HeadingPerturbation(config())
    for i in range(10):
        raw = packet(i * 0.005)
        x, rx = a.apply(raw)
        y, ry = b.apply(raw)
        y, _ = h.apply(y)
        assert rx == ry
        np.testing.assert_array_equal(
            x.imu.specific_force_body_mps2, y.imu.specific_force_body_mps2
        )
        np.testing.assert_array_equal(x.position.position_enu_m, y.position.position_enu_m)


@pytest.mark.parametrize(
    "change",
    [
        {"std_rad": -1.0},
        {"std_rad": float("nan")},
        {"bias_rad": float("inf")},
        {"seed": True},
        {"start_s": -1.0},
        {"std_rad": False},
    ],
)
def test_invalid_heading_declarations_reject(change):
    with pytest.raises(ValueError):
        HeadingPerturbation(config(**change))


def test_step_is_not_clipped_or_subtracted_and_unchanged_nis_rejects():
    base = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
        "estimator"
    ]
    estimator = AidedInertialEstimator(base)
    estimator.initialize(packet(0.0, 0.0), stationary_prior=True)
    # The real step occurs after alignment; the broad startup attitude prior
    # must first be constrained by ordinary heading observations.
    for i in range(1, 30):
        nominal = packet(i * 0.005, 0.0)
        if i % 10:
            nominal = replace(nominal, heading=None)
        estimator.update(nominal)
    h = HeadingPerturbation(config(std_rad=0.0, bias_rad=0.05, start_s=0.15))
    measured, r = h.apply(packet(0.15, 0.0))
    assert abs(measured.heading.yaw_rad - 0.05) < 1e-15 and r["applied_bias_rad"] == 0.05
    with pytest.raises(NavigationEstimateRejected, match="innovation"):
        estimator.update(measured)
    assert (
        estimator.config["heading_fix_std_rad"] == 0.002
        and estimator.config["heading_nis_limit"] == 10.83
    )


def test_every_case_keeps_existing_filter_controller_sensor_and_geometry_settings():
    spec = json.loads(SPEC.read_text())
    assert len(spec["tasks"]) == 9
    for task in spec["tasks"]:
        _, _, p, case, forest = configuration(task["id"])
        _, _, old, old_case, old_forest = baseline_configuration(task["base_case_id"])
        assert case == old_case and forest == old_forest
        for key in old:
            if key not in {"protocol_id", "recovery_landing_task"}:
                assert p[key] == old[key]
    assert (
        configuration("heading_combined_seed1")[2]["heading_perturbation"]
        == configuration("heading_combined_seed1_repeat")[2]["heading_perturbation"]
    )
