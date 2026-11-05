"""The prepared path keeps immutable stages, quadrature bits and rejection boundaries."""

import json
from dataclasses import FrozenInstanceError
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from core.state.errors import StateError
from navigation.ground import CompliantGround
from navigation.prepared_imu import PreparedNavigationStream
from navigation.sensing import EstimatedNavigationStream
from simulation.clock import SimulationStep
from simulation.runner.assembly import _SharedStageState
from simulation.runner.prepared_state import PreparedStageState


def test_prepared_stage_rotation_is_bitwise_equal_and_immutable():
    rng = np.random.default_rng(20261106)
    for i in range(300):
        vector = rng.normal(size=13)
        vector[6:10] *= (1e-6, 1.0, 1e6)[i % 3]
        vector[i % 13] = -0.0
        old = _SharedStageState._compact_snapshot(vector)
        new = PreparedStageState._compact_snapshot(vector)
        assert new.as_vector().tobytes() == old.as_vector().tobytes()
        assert new.rotation_wb.tobytes() == old.rotation_wb.tobytes()
        assert new.rotation_wb is new.rotation_wb
        with pytest.raises(FrozenInstanceError):
            new._snapshot_norm = 2.0
        vector[:] = 0.0
        for array in (
            new.position_world_m,
            new.velocity_world_mps,
            new.attitude_wb,
            new.angular_velocity_body_radps,
            new.rotation_wb,
        ):
            with pytest.raises(ValueError):
                array.setflags(write=True)


@pytest.mark.parametrize(
    "vector",
    [np.zeros(12), np.zeros(13), np.full(13, np.nan), np.full(13, np.inf), np.full(13, 1e-300)],
)
def test_prepared_stage_keeps_invalid_state_rejection(vector):
    for cls in (_SharedStageState, PreparedStageState):
        with pytest.raises(StateError):
            cls._compact_snapshot(vector)


def stream(cls, folder, prepared):
    folder.mkdir()
    root = Path(__file__).resolve().parents[2]
    protocol = json.loads((root / "configs/autonomy/phase3_estimated_navigation.json").read_text())
    ground = json.loads((root / "configs/autonomy/phase2_truth_navigation.json").read_text())[
        "ground"
    ]

    class AnalyticPlant:
        def derivative_and_stage(self, step, vector, held):
            factory = PreparedStageState if prepared else _SharedStageState
            derivative = np.zeros(13)
            derivative[3:6] = vector[:3] + 0.1 * step.time_s
            return derivative, factory._compact_snapshot(vector)

    return cls(
        plant=AnalyticPlant(),
        environment=CompliantGround(ground, 1.0),
        protocol=protocol,
        params=SimpleNamespace(environment=SimpleNamespace(gravity_mps2=9.80665)),
        journal=SimpleNamespace(path=folder, event=lambda event: None, manifest={}),
        share_rk_stage=True,
    )


def test_packed_quadrature_preserves_bits_across_steps_and_resets(tmp_path):
    old = stream(EstimatedNavigationStream, tmp_path / "old", False)
    new = stream(PreparedNavigationStream, tmp_path / "new", True)
    rng = np.random.default_rng(20261106)
    try:
        for index in range(40):
            step = SimulationStep(index, index * 0.001, 0.001 if index % 2 else 0.002)
            held = SimpleNamespace(source_step_index=index)
            for _ in range(4):
                vector = rng.normal(size=13)
                vector[10] = -0.0
                assert (
                    old.dynamics(step, vector, held).tobytes()
                    == new.dynamics(step, vector, held).tobytes()
                )
            assert not old.quadrature and not new.quadrature
            assert old.integrated_dt == new.integrated_dt
            assert old.last_integrated_index == new.last_integrated_index == index
            assert old.delta_velocity.tobytes() == new.delta_velocity.tobytes()
            assert old.delta_angle.tobytes() == new.delta_angle.tobytes()
            if index % 5 == 4:
                for item in (old, new):
                    item.delta_velocity = np.zeros(3)
                    item.delta_angle = np.zeros(3)
                    item.integrated_dt = 0.0
        vector = rng.normal(size=13)
        for item in (old, new):
            with pytest.raises(ValueError, match="current held"):
                item.dynamics(step, vector, SimpleNamespace(source_step_index=-1))
            item.dynamics(step, vector, held)
            with pytest.raises(ValueError, match="Incomplete"):
                item.dynamics(
                    SimulationStep(40, 0.04, 0.001), vector, SimpleNamespace(source_step_index=40)
                )
    finally:
        old.close()
        new.close()


def test_prepared_imu_requires_shared_stages():
    with pytest.raises(ValueError, match="shared RK"):
        PreparedNavigationStream(share_rk_stage=False)


def test_prepared_viewer_option_is_explicit_and_changes_execution_identity():
    from visualization.live_autonomy import LiveAutonomyFlight

    with pytest.raises(ValueError, match=r"requires the 1\.0"):
        LiveAutonomyFlight("forest_l1_medium", prepared_state_imu=True)
    old = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True)
    new = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, prepared_state_imu=True)
    assert not old.prepared_state_imu and new.prepared_state_imu
    assert old.configuration_sha256 != new.configuration_sha256
