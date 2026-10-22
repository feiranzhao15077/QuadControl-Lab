"""The IMU quadrature observer preserves RK4 state bytes and emits physical deltas."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from core.state import stationary_state
from navigation.ground import CompliantGround
from navigation.sensing import EstimatedNavigationStream
from simulation.clock import SimulationClock
from simulation.integrator import RungeKutta4Integrator


def test_imu_quadrature_cannot_advance_or_change_vehicle_state(tmp_path):
    root = Path(__file__).resolve().parents[2]
    protocol = json.loads((root / "configs/autonomy/phase3_estimated_navigation.json").read_text())
    ground_config = json.loads(
        (root / "configs/autonomy/phase2_truth_navigation.json").read_text()
    )["ground"]
    acceleration = np.array([0.2, -0.1, 0.05])

    class AnalyticPlant:
        def state_derivative(self, step, vector, held):
            derivative = np.zeros(13)
            derivative[:3] = vector[3:6]
            derivative[3:6] = acceleration
            return derivative

    plant = AnalyticPlant()
    events = []
    stream = EstimatedNavigationStream(
        plant=plant,
        environment=CompliantGround(ground_config, 1.0),
        protocol=protocol,
        params=SimpleNamespace(environment=SimpleNamespace(gravity_mps2=9.80665)),
        journal=SimpleNamespace(path=tmp_path, event=events.append),
    )
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.005, duration_s=0.01
    )
    first = second = stationary_state(altitude_m=1.0).as_vector()
    integrator = RungeKutta4Integrator()
    try:
        while not clock.finished:
            step = clock.current_step()
            held = SimpleNamespace(source_step_index=step.step_index)
            first = integrator.step(
                derivative=lambda state, current_step=step, current_input=held: (
                    plant.state_derivative(current_step, state, current_input)
                ),
                state=first,
                dt_s=0.001,
            ).state
            second = integrator.step(
                derivative=lambda state, current_step=step, current_input=held: stream.dynamics(
                    current_step, state, current_input
                ),
                state=second,
                dt_s=0.001,
            ).state
            assert np.array_equal(first, second)
            assert clock.step_index == step.step_index
            clock.advance()
        assert stream.integrated_dt == pytest.approx(0.01)
        assert np.allclose(
            stream.delta_velocity, (acceleration + np.array([0.0, 0.0, 9.80665])) * 0.01, atol=1e-15
        )
        assert np.array_equal(stream.delta_angle, [0.0, 0.0, 0.0])
        assert stream.last_integrated_index == 9 and not stream.quadrature
    finally:
        stream.close()
