"""Rejected sensor-boundary prototype, isolated from every runtime entry point.

This frozen benchmark context duplicates the original boundary checks. It is not
an admitted sensor implementation. Reassess all contracts before any future use.
"""

from dataclasses import dataclass, field
from math import isfinite

import numpy as np

from core.contracts import ObservationSource
from core.motor import RotorForces, SaturationResult
from core.state import QuadState
from simulation.motors import RotorState, RotorStepResult
from simulation.runner.assembly import PlantInput
from simulation.scheduler import CommittedState


def input_arrays(value):
    saturation, forces = value.rotor_step.saturation, value.rotor_forces
    return (
        saturation.command_radps2,
        saturation.clamped_radps2,
        forces.thrust_N,
        forces.drag_torque_Nm,
        forces.yaw_torque_body_Nm,
        saturation.clamped_low,
        saturation.clamped_high,
        forces.above_omega_max,
        forces.below_omega_min,
    )


def _immutable_bytes(array):
    if type(array) is not np.ndarray or array.dtype.hasobject:
        return False
    root = array
    while isinstance(root, np.ndarray):
        if root.flags.writeable:
            return False
        root = root.base
    return type(root) is bytes


def independent_input_snapshot(value):
    standard = (
        type(value) is PlantInput
        and type(value.rotor_step) is RotorStepResult
        and type(value.rotor_step.state) is RotorState
        and type(value.rotor_step.saturation) is SaturationResult
        and type(value.rotor_forces) is RotorForces
    )
    if not standard:
        return PlantInput(value.rotor_step, value.rotor_forces, value.source_step_index)
    values = input_arrays(value)
    if not all(_immutable_bytes(array) for array in values):
        return PlantInput(value.rotor_step, value.rotor_forces, value.source_step_index)
    if type(value.source_step_index) is not int or value.source_step_index < -1:
        raise ValueError("PlantInput source step must be -1 or a non-negative int")
    # Preserve the original speed validation. Each view has independent shape/dtype metadata.
    rotor_state = RotorState(value.rotor_step.state.rotor_speed_radps)
    arrays = tuple(array.view() for array in values)
    saturation = SaturationResult(arrays[0], arrays[1], arrays[5], arrays[6])
    forces = value.rotor_forces
    copied_forces = RotorForces(
        arrays[2],
        arrays[3],
        arrays[4],
        float(forces.total_thrust_N),
        float(forces.total_yaw_torque_body_Nm),
        arrays[7],
        arrays[8],
    )
    result = object.__new__(PlantInput)
    object.__setattr__(
        result,
        "rotor_step",
        RotorStepResult(rotor_state, bool(value.rotor_step.quasi_static), saturation),
    )
    object.__setattr__(result, "rotor_forces", copied_forces)
    object.__setattr__(result, "source_step_index", value.source_step_index)
    return result


@dataclass(frozen=True, slots=True)
class CandidateSensorContext:
    """Owned, immutable snapshot of one committed sensor boundary.

    State, holders and array metadata are independent. Admitted input arrays
    share only immutable byte storage. This prototype is benchmark-only.
    """

    time_s: float
    physics_step_index: int
    dt_physics_s: float
    committed_state: CommittedState
    previous_held_plant_input: PlantInput
    acceleration_world_mps2: np.ndarray
    source: ObservationSource
    state: QuadState = field(init=False)
    committed_state_step_index: int = field(init=False)
    held_input_step_index: int = field(init=False)

    def __post_init__(self) -> None:
        if not isfinite(self.time_s) or self.time_s < 0.0:
            raise ValueError("sensor context time must be finite and non-negative")
        if type(self.physics_step_index) is not int or self.physics_step_index < 0:
            raise ValueError("sensor context physics step index must be a non-negative int")
        if not isfinite(self.dt_physics_s) or self.dt_physics_s <= 0.0:
            raise ValueError("sensor context physics period must be positive and finite")
        if self.time_s != self.physics_step_index * self.dt_physics_s:
            raise ValueError("sensor context time does not match its exact physics step")
        if not isinstance(self.committed_state, CommittedState):
            raise TypeError("sensor context requires a scheduler committed state")
        if self.committed_state.step_index != self.physics_step_index:
            raise ValueError("committed state step does not match the sensor step")
        if not isinstance(self.previous_held_plant_input, PlantInput):
            raise TypeError("sensor context requires the previous held PlantInput")
        expected_input_step = self.physics_step_index - 1
        if self.previous_held_plant_input.source_step_index != expected_input_step:
            raise ValueError("held input does not come from the preceding physics step")
        if self.source is not ObservationSource.ESTIMATED:
            raise ValueError("sensor context source must be ESTIMATED")
        input_value = self.previous_held_plant_input
        object.__setattr__(
            self,
            "previous_held_plant_input",
            self._copy_held_input(input_value),
        )
        object.__setattr__(self, "state", self._copy_state(self.committed_state.vector))
        object.__setattr__(self, "committed_state_step_index", self.committed_state.step_index)
        object.__setattr__(self, "held_input_step_index", expected_input_step)
        acceleration = np.asarray(self.acceleration_world_mps2, dtype=float)
        if acceleration.shape != (3,) or not np.all(np.isfinite(acceleration)):
            raise ValueError("world acceleration must be a finite three-vector")
        object.__setattr__(
            self,
            "acceleration_world_mps2",
            np.frombuffer(acceleration.tobytes(), dtype=float),
        )

    def _copy_held_input(self, value):
        return independent_input_snapshot(value)

    def _copy_state(self, vector):
        return QuadState.from_vector_compact(vector)
