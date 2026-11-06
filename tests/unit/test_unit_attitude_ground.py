"""Ground uses an explicit unit view without weakening C-13 or mutating RK states."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from core.state import QuadState, rotation_from_quaternion
from core.state.errors import QuaternionError
from navigation.ground import CompliantGround
from navigation.sensing import EstimatedNavigationStream
from navigation.unit_attitude_ground import UnitAttitudeGround
from simulation.runner.prepared_state import PreparedStageState


def ground(cls):
    with open("configs/autonomy/phase2_truth_navigation.json", encoding="utf-8") as stream:
        return cls(json.load(stream)["ground"], 1.0, cache_airborne=True)


def test_all_legacy_admitted_contact_and_force_outputs_remain_exact():
    old, new = ground(CompliantGround), ground(UnitAttitudeGround)
    rng = np.random.default_rng(20261106103)
    for index in range(400):
        vector = rng.normal(size=13)
        vector[2] = rng.uniform(-0.02, 0.5)
        vector[6:10] /= np.linalg.norm(vector[6:10])
        vector[6:10] *= 1.0 + rng.uniform(-8e-10, 8e-10)
        vector[index % 13] = -0.0 if index % 13 not in range(6, 10) else vector[index % 13]
        state = PreparedStageState._compact_snapshot(vector)
        for left, right in zip(old.contact(state), new.contact(state), strict=True):
            assert left.tobytes() == right.tobytes()
        a, b = old.forces(state=state, time_s=1.0), new.forces(state=state, time_s=1.0)
        assert a.force_world_N.tobytes() == b.force_world_N.tobytes()
        assert a.torque_body_Nm.tobytes() == b.torque_body_Nm.tobytes()
    assert new.report()["normalized_consumer_views"] == 0


@pytest.mark.parametrize("factory", [QuadState.from_vector, PreparedStageState._compact_snapshot])
def test_explicit_view_preserves_raw_drift_and_matches_legacy_on_normalized_state(factory):
    vector = np.array(
        [0.0, 0.0, 0.115, 0.02, -0.03, -0.05, 1.0 + 1.037e-9, 0.0, 0.0, 0.0, 0.1, -0.2, 0.03]
    )
    state = factory(vector)
    before = state.as_vector().tobytes()
    old, new = ground(CompliantGround), ground(UnitAttitudeGround)
    with pytest.raises(QuaternionError):
        old.forces(state=state, time_s=117.196)
    with pytest.raises(QuaternionError):
        rotation_from_quaternion(state.attitude_wb)
    expected = old.forces(state=state.normalised(), time_s=117.196)
    actual = new.forces(state=state, time_s=117.196)
    assert actual.force_world_N.tobytes() == expected.force_world_N.tobytes()
    assert actual.torque_body_Nm.tobytes() == expected.torque_body_Nm.tobytes()
    assert before == state.as_vector().tobytes()
    assert state.quaternion_norm_error > 1e-9
    assert new.report()["normalized_consumer_views"] == 1
    assert new.report()["first_normalized_view"]["time_s"] == 117.196


def test_sensing_admits_only_the_exact_audited_ground_types(tmp_path):
    class UnknownGround(UnitAttitudeGround):
        pass

    with pytest.raises(TypeError, match="audited pure environment"):
        EstimatedNavigationStream(
            plant=None, environment=ground(UnknownGround), protocol={}, params=None, journal=None
        )
    with open("configs/autonomy/phase3_estimated_navigation.json", encoding="utf-8") as source:
        protocol = json.load(source)
    stream = EstimatedNavigationStream(
        plant=object(),
        environment=ground(UnitAttitudeGround),
        protocol=protocol,
        params=SimpleNamespace(environment=SimpleNamespace(gravity_mps2=9.80665)),
        journal=SimpleNamespace(path=tmp_path, event=lambda event: None, manifest={}),
        share_rk_stage=True,
    )
    stream.close()
