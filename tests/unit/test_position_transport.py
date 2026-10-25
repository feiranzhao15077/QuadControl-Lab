"""Preserve source time/noise while probing loss and unsupported delayed fusion."""

import copy
from dataclasses import replace

import numpy as np
import pytest

from core.contracts.navigation_measurement import PositionFix
from estimation.navigation import NavigationEstimateRejected
from navigation.guarded_forest_development import configuration, make_mission
from navigation.measurement_noise import WhiteMeasurementNoise
from navigation.position_transport import PositionTransport
from tests.unit.test_aided_inertial_navigation import packet
from tests.unit.test_guarded_covariance import initialized
from tests.unit.test_covariance_matching import PROFILES
from tools.position_transport_reference import ReferenceTransport


def config(mode="PASSTHROUGH", drop=0., delay=0.):
    return dict(model="POSITION_TRANSPORT_V1", mode=mode, start_s=.05,
                drop_duration_s=drop, delay_s=delay)


@pytest.mark.parametrize("cfg", [config(), config("BURST_DROP", drop=.05),
                                  config("DELAY_AFTER", delay=.02)])
def test_noise_draws_preserved_and_independent_delivery_oracle_agrees(cfg):
    noise = [WhiteMeasurementNoise({**PROFILES["medium"], "seed": 20261021082}, .005)
             for _ in range(2)]
    runtime, oracle = PositionTransport(cfg), ReferenceTransport(cfg)
    for i in range(61):
        p = packet(i * .005, [i * .001, 0, 0] if i % 10 == 0 else None, 0.)
        if i:
            p = replace(p, integrated_dt_s=.005, delta_velocity_body_mps=np.zeros(3),
                        delta_angle_body_rad=np.zeros(3))
        a, ar = noise[0].apply(p)
        b, br = noise[1].apply(p)
        assert ar == br
        delivered, record = runtime.apply(a)
        expected, reference = oracle.apply(b)
        assert record == reference
        assert delivered.imu is a.imu and delivered.heading is a.heading
        if cfg["mode"] == "PASSTHROUGH":assert delivered is a
        if delivered.position:
            np.testing.assert_array_equal(delivered.position.position_enu_m, expected.position.position_enu_m)
            assert delivered.position.time_s == expected.position.time_s


def test_delayed_fix_keeps_original_time_and_estimator_refuses_it():
    e = initialized()
    transport = PositionTransport(config("DELAY_AFTER", delay=.02))
    first, _ = transport.apply(packet(0., [0, 0, 0], 0.))
    assert first.position.time_s == 0
    delayed = None
    for i in range(1, 15):
        p, _ = transport.apply(packet(i * .005, [0, 0, 0] if i % 10 == 0 else None, 0.))
        if p.position is not None:delayed = p
        if i < 14:e.update(p)
    assert delayed.imu.time_s == .07 and delayed.position.time_s == .05
    with pytest.raises(NavigationEstimateRejected, match="timestamp is stale"):
        e.update(delayed)


def test_short_loss_recovers_but_long_loss_latches_invalid_at_original_age():
    for duration, refuses in [(.05, False), (.20, True)]:
        e, transport = initialized(), PositionTransport(config("BURST_DROP", drop=duration))
        transport.apply(packet(0., [0, 0, 0], 0.))
        rejected = False
        for i in range(1, 45):
            p, _ = transport.apply(packet(i * .005, [0, 0, 0] if i % 10 == 0 else None, 0.))
            try:e.update(p)
            except NavigationEstimateRejected as error:
                assert "aiding is stale" in str(error) and p.imu.time_s == .155
                rejected = True
                break
        assert rejected == refuses


def test_transport_does_not_repair_bad_generation_timestamps():
    transport = PositionTransport(config())
    transport.apply(packet(0., [0, 0, 0], 0.))
    with pytest.raises(ValueError, match="generation timestamp"):
        transport.apply(replace(packet(.005), position=PositionFix(0., np.zeros(3))))


@pytest.mark.parametrize("suffix", ["", "_seed2", "_seed3", "_repeat"])
def test_transport_configuration_preserves_baseline_safety_and_noise(suffix):
    spec, _, protocol, case = configuration("forest_l2_transport_drop050" + suffix)
    task = next(t for t in spec["tasks"] if t["id"] == "forest_l2_transport_drop050" + suffix)
    _, _, baseline, original_case = configuration(task["baseline_case_id"])
    expected = copy.deepcopy(baseline)
    expected.pop("forest_speed_experiment")
    for key in ("protocol_id", "noise_development_task", "guarded_forest",
                "position_transport", "position_transport_experiment"):
        expected[key] = protocol[key]
    assert expected == protocol and case == original_case
    mission = make_mission(protocol, case)
    assert mission.navigator.plan.limits["speed_mps"] == .18
    assert not {"position_transport", "position_transport_experiment"} & mission.navigator.protocol.keys()
