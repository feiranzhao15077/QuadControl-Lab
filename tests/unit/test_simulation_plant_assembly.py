"""Unit contracts for the actuator-to-state plant composition root."""

from __future__ import annotations

import pathlib

import numpy as np
import pytest

from core.mixer import rotor_positions_body_m
from core.params import QuadParams
from core.state import stationary_state
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorModelProtocol,
    RotorState,
    RotorStepResult,
)
from simulation.runner import PlantInput, SimulationPlant
from tests.source_scan import imported_modules

pytestmark = pytest.mark.unit

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]


class _CountingRotorModel:
    def __init__(self, delegate: RotorModelProtocol) -> None:
        self._delegate = delegate
        self.calls = 0

    @property
    def tau_m_s(self) -> float:
        return self._delegate.tau_m_s

    def step(
        self,
        *,
        command: RotorCommand,
        state: RotorState,
        params: QuadParams,
        dt_s: float,
    ) -> RotorStepResult:
        self.calls += 1
        return self._delegate.step(
            command=command,
            state=state,
            params=params,
            dt_s=dt_s,
        )


def _plant(
    params: QuadParams,
    *,
    initial_rotor_state: RotorState | None = None,
    rotor_model: RotorModelProtocol | None = None,
) -> SimulationPlant:
    return SimulationPlant(
        params=params,
        rotor_model=(
            FirstOrderRotorModel(spec=RotorDynamicsSpec())
            if rotor_model is None
            else rotor_model
        ),
        initial_rotor_state=(
            RotorState.at_rest(rotor_count=params.frame.rotor_count)
            if initial_rotor_state is None
            else initial_rotor_state
        ),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )


def test_advance_input_calls_rotor_model_once_and_maps_the_new_state(
    params: QuadParams,
) -> None:
    counting = _CountingRotorModel(
        FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0))
    )
    plant = _plant(params, rotor_model=counting)
    command = RotorCommand(
        rotor_speed_squared_radps2=np.full(params.frame.rotor_count, 250000.0)
    )

    held = plant.advance_input(
        SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001),
        stationary_state().as_vector(),
        command,
    )

    assert counting.calls == 1
    np.testing.assert_array_equal(
        plant.rotor_state.rotor_speed_squared_radps2,
        command.rotor_speed_squared_radps2,
    )
    np.testing.assert_array_equal(
        held.rotor_step.state.rotor_speed_radps,
        plant.rotor_state.rotor_speed_radps,
    )


def test_plant_input_freezes_core_motor_arrays(params: QuadParams) -> None:
    command = RotorCommand(
        rotor_speed_squared_radps2=np.full(params.frame.rotor_count, 160000.0)
    )
    held = _plant(params).advance_input(
        SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001),
        stationary_state().as_vector(),
        command,
    )

    assert isinstance(held, PlantInput)
    with pytest.raises(ValueError):
        held.rotor_forces.thrust_N[0] = 0.0
    with pytest.raises(ValueError):
        held.rotor_step.saturation.clamped_radps2[0] = 0.0


def test_plant_rejects_missing_rotor_command_without_choosing_failure_policy(
    params: QuadParams,
) -> None:
    with pytest.raises(TypeError, match="P6-5-O-1"):
        _plant(params).advance_input(
            SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001),
            stationary_state().as_vector(),
            None,
        )


def test_derivative_requires_a_held_plant_input(params: QuadParams) -> None:
    with pytest.raises(TypeError, match="PlantInput"):
        _plant(params).state_derivative(
            SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001),
            stationary_state().as_vector(),
            None,
        )


def test_plant_constructor_rejects_rotor_count_mismatch(params: QuadParams) -> None:
    with pytest.raises(ValueError, match="initial rotor count mismatch"):
        _plant(params, initial_rotor_state=RotorState.at_rest(rotor_count=2))


def test_assembly_does_not_depend_on_control_config_or_verification_layers() -> None:
    imports = imported_modules(REPO_ROOT / "simulation" / "runner" / "assembly.py")
    forbidden = ("controllers", "configs", "experiments")
    assert all(not module.startswith(forbidden) for module in imports)
