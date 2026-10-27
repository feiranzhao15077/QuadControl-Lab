"""Compare causal delivery with an independently rebuilt chronological batch EKF."""

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ObservationProviderStatus
from core.contracts.navigation_measurement import PositionFix
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected
from estimation.navigation.delayed import DelayedPositionEstimator, navigation_estimator
from tests.unit.test_aided_inertial_navigation import packet
from tests.unit.test_guarded_covariance import initialized
from tools.delayed_position_reference import ReferenceDelayedEstimator


def config():
    return {**initialized().config, "delayed_position_fusion": {
        "model": "BOUNDED_POSITION_REPLAY_V1", "maximum_delay_s": .04}}


def start():
    e = DelayedPositionEstimator(config())
    e.initialize(packet(0., [0, 0, 0], 0.), stationary_prior=True)
    return e


@pytest.mark.parametrize("delay_ticks", [0, 4, 8])
def test_current_state_and_full_covariance_equal_chronological_batch(delay_ticks):
    e, generated, arrived = start(), {}, {}
    first = packet(0., [0, 0, 0], 0.)
    window_oracle = ReferenceDelayedEstimator(config())
    window_oracle.initialize(first, stationary_prior=True)
    immutable_outputs = []
    for i in range(1, 121):
        t = i * .005
        p = packet(t, [.002 * np.sin(t), 0, 0] if i % 10 == 0 else None,
                   .001 * np.sin(t) if i % 10 == 0 else None,
                   np.array([.005 * np.sin(t), .003 * np.cos(t), 9.80665]))
        generated[i] = p
        if p.position is not None:
            arrived[i + delay_ticks] = p.position
        output = e.update(replace(p, position=arrived.get(i)))
        checked = window_oracle.update(replace(p, position=arrived.get(i)))
        np.testing.assert_array_equal(output.state.as_vector(), checked.state.as_vector())
        np.testing.assert_array_equal(e.covariance, window_oracle.covariance)
        assert e.fusion_record == window_oracle.fusion_record
        # Full-history oracle: only fixes that have arrived by this current tick,
        # placed back on their exact original boundaries. No runtime snapshots.
        oracle = AidedInertialEstimator(config())
        oracle.initialize(first, stationary_prior=True)
        for j, source in generated.items():
            known = source.position if j + delay_ticks <= i else None
            expected = oracle.update(replace(source, position=known))
        np.testing.assert_array_equal(output.state.as_vector(), expected.state.as_vector())
        np.testing.assert_array_equal(e.covariance, oracle.covariance)
        assert e.position_time == oracle.position_time
        assert output.timestamp == t and len(e._history) <= 9
        immutable_outputs.append((output, output.state.as_vector().copy()))
    for old, vector in immutable_outputs:
        np.testing.assert_array_equal(old.state.as_vector(), vector)
    assert e.delayed_updates == (0 if delay_ticks == 0 else 11)


@pytest.mark.parametrize("fault", ["future", "duplicate", "outside", "off_grid", "source"])
def test_invalid_delivery_latches_invalid_without_automatic_recovery(fault):
    e = start()
    for i in range(1, 19):
        e.update(packet(i * .005, [0, 0, 0] if i == 10 else None, 0.))
    sample_time = dict(future=.10, duplicate=.05, outside=.051,
                       off_grid=.081, source=.09)[fault]
    bad = replace(packet(.095, heading=0.), position=PositionFix(
        sample_time, np.zeros(3), "TRUTH" if fault == "source" else "SIMULATED_POSITION_FIX"))
    with pytest.raises(NavigationEstimateRejected):
        e.update(bad)
    assert e.status is ObservationProviderStatus.INVALID
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        e.update(packet(.10))
    e.reset()
    assert not e._history and e.delayed_updates == 0


def test_delayed_moderate_outlier_keeps_old_accepted_sample_age():
    e = start()
    for i in range(1, 15):
        p = packet(i * .005, heading=0.)
        if i == 14:p = replace(p, position=PositionFix(.05, np.array([.04, 0, 0])))
        e.update(p)
    assert not e.fusion_record["accepted"]
    assert e.position_time == 0 and e.position_received_time == .05
    assert e.innovation_records["position"]["decision"] == "PREDICTION_ONLY"
    for i in range(15, 31): e.update(packet(i * .005, heading=0.))
    with pytest.raises(NavigationEstimateRejected, match="aiding is stale"):
        e.update(packet(.155, heading=0.))


def test_delayed_severe_innovation_and_bad_current_imu_remain_fatal():
    for fault in ("innovation", "imu"):
        e = start()
        for i in range(1, 14): e.update(packet(i * .005, heading=0.))
        p = replace(packet(.07, heading=0.), position=PositionFix(
            .05, np.array([1., 0, 0]) if fault == "innovation" else np.zeros(3)))
        if fault == "imu":p = replace(p, integrated_dt_s=.001)
        with pytest.raises(NavigationEstimateRejected): e.update(p)
        assert e.status is ObservationProviderStatus.INVALID


@pytest.mark.parametrize("bound", [0., .045, float('nan'), True])
def test_replay_bound_is_explicit_and_legacy_factory_stays_strict(bound):
    cfg = config()
    cfg['delayed_position_fusion']['maximum_delay_s'] = bound
    with pytest.raises(ValueError):DelayedPositionEstimator(cfg)
    assert type(navigation_estimator(initialized().config)) is AidedInertialEstimator


def test_frozen_tasks_change_only_transport_and_explicit_replay_opt_in():
    from navigation.guarded_forest_development import configuration, make_mission

    spec, _, _, _ = configuration('forest_l2_delayed_delay020')
    for task in spec['tasks']:
        _, _, current, scene = configuration(task['id'])
        _, _, original, original_scene = configuration(task['baseline_case_id'])
        changed = set(current) | set(original)
        excluded = {'protocol_id', 'forest_speed_experiment', 'noise_development_task',
                    'guarded_forest', 'position_transport', 'position_transport_experiment',
                    'delayed_position_fusion'}
        assert {k: current.get(k) for k in changed-excluded} == {
            k: original.get(k) for k in changed-excluded}
        assert scene == original_scene
        assert make_mission(current, scene).navigator.plan.limits['speed_mps'] == .18
    old = configuration('forest_l2_transport_delay020')[2]
    assert 'delayed_position_fusion' not in old
