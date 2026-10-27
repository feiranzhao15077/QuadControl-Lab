"""Failover accepts only the declared position timeout with a healthy shadow."""


import numpy as np
import pytest

from core.contracts import ObservationProviderStatus, ObservationSource
from core.contracts.navigation_measurement import PositionFix
from estimation.navigation.delayed import DelayedPositionEstimator
from estimation.navigation.filter import NavigationEstimateRejected
from estimation.navigation.recovery import BACKUP_SOURCE, PositionFailover
from navigation.recovery_sensor import SimulatedBackupPosition
from tests.unit.test_aided_inertial_navigation import packet
from tests.unit.test_delayed_position_fusion import config


def settings(**changes):
    return {
        "model": "SHADOW_POSITION_RECOVERY_V1",
        "backup_seed": 9191,
        "backup_position_std_m": 0.005,
        "backup_dropout_start_s": None,
        "agreement_max_age_s": 0.01,
        "position_difference_limit_m": 0.03,
        "velocity_difference_limit_mps": 0.05,
        "backup_position_max_age_s": 0.05,
        **changes,
    }


def fresh_supervisor(**changes):
    c = config()
    supervisor = PositionFailover(
        DelayedPositionEstimator(c), c, settings(**changes), gravity_mps2=9.80665
    )
    supervisor.process(
        packet(0.0, [0, 0, 0], 0.0), PositionFix(0.0, np.zeros(3), BACKUP_SOURCE), initial=True
    )
    return supervisor


def update(supervisor, i, *, primary=True, backup=True, heading=True):
    t = i * 0.005
    fix = [0, 0, 0] if primary and i % 10 == 0 else None
    h = 0.0 if heading and i % 10 == 0 else None
    backup_fix = PositionFix(t, np.zeros(3), BACKUP_SOURCE) if backup and i % 10 == 0 else None
    return supervisor.process(packet(t, fix, h), backup_fix)


def test_position_timeout_switches_once_and_never_revives_primary():
    supervisor = fresh_supervisor()
    for i in range(1, 81):
        result = update(supervisor, i, primary=i < 20)
    assert supervisor.active == "BACKUP"
    assert supervisor.primary.status is ObservationProviderStatus.INVALID
    assert result.source is ObservationSource.ESTIMATED
    assert supervisor.switch_event["time_s"] == pytest.approx(0.205)
    assert supervisor.pop_event()["backup_source"] == BACKUP_SOURCE
    assert supervisor.pop_event() is None
    # Later primary fixes do not cause any automatic switch-back.
    assert supervisor.active == "BACKUP"


def test_both_position_sources_stale_refuses_before_a_backup_observation():
    supervisor = fresh_supervisor()
    for i in range(1, 41):
        update(supervisor, i, primary=i < 20, backup=i < 20)
    with pytest.raises(NavigationEstimateRejected, match="recovery unavailable"):
        update(supervisor, 41, primary=False, backup=False)
    assert supervisor.active == "PRIMARY"
    assert supervisor.backup.status is ObservationProviderStatus.INVALID


def test_failed_recent_agreement_refuses_switch():
    supervisor = fresh_supervisor(position_difference_limit_m=1e-9)
    for i in range(1, 41):
        update(supervisor, i, primary=i < 20)
    # A different, sensor-only shadow estimate violates the independently set bound.
    supervisor.last_agreement["position_difference_m"] = 0.1
    with pytest.raises(NavigationEstimateRejected, match="agreement=False"):
        update(supervisor, 41, primary=False)


@pytest.mark.parametrize("fault", ["outlier", "heading_dropout", "wrong_backup_source"])
def test_unapproved_or_common_sensor_fault_does_not_fail_over(fault):
    supervisor = fresh_supervisor()
    if fault == "outlier":
        with pytest.raises(NavigationEstimateRejected, match="position_timeout=False"):
            supervisor.process(packet(0.005, [1, 0, 0], None), None)
    elif fault == "heading_dropout":
        for i in range(1, 31):
            update(supervisor, i, heading=False)
        with pytest.raises(NavigationEstimateRejected, match="position_timeout=False"):
            update(supervisor, 31, heading=False)
    else:
        wrong = PositionFix(0.05, np.zeros(3), "SIMULATED_POSITION_FIX")
        for i in range(1, 10):
            update(supervisor, i)
        supervisor.process(packet(0.05, [0, 0, 0], 0.0), wrong)
        for i in range(11, 41):
            update(supervisor, i, primary=i < 20)
        with pytest.raises(NavigationEstimateRejected, match="backup_fresh=False"):
            update(supervisor, 41, primary=False)
    assert supervisor.active == "PRIMARY"


def test_backup_failure_after_switch_terminates_and_does_not_revive_primary():
    supervisor = fresh_supervisor()
    for i in range(1, 42):
        update(supervisor, i, primary=i < 20)
    for i in range(42, 71):
        update(supervisor, i, primary=False, backup=False)
    with pytest.raises(NavigationEstimateRejected, match="aiding is stale"):
        update(supervisor, 71, primary=False, backup=False)
    assert supervisor.active == "BACKUP"
    assert supervisor.primary.status is ObservationProviderStatus.INVALID


def test_backup_sensor_draws_are_independent_deterministic_and_source_identified():
    one = SimulatedBackupPosition(settings(backup_dropout_start_s=0.05))
    two = SimulatedBackupPosition(settings(backup_dropout_start_s=0.05))
    first, record = one.sample(0.0, np.zeros(3))
    second, same = two.sample(0.0, np.zeros(3))
    np.testing.assert_array_equal(first.position_enu_m, second.position_enu_m)
    assert record == same and first.source == BACKUP_SOURCE
    fix, dropped = one.sample(0.05, np.zeros(3))
    assert fix is None and dropped["dropped"]


@pytest.mark.parametrize(
    "field,value",
    [
        ("backup_position_std_m", 0.1),
        ("agreement_max_age_s", float("nan")),
        ("backup_seed", -1),
        ("backup_dropout_start_s", 0.0),
    ],
)
def test_bad_recovery_settings_are_rejected(field, value):
    with pytest.raises(ValueError):
        fresh_supervisor(**{field: value})
