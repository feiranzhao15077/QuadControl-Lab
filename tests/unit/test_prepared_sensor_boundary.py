"""Buffer reuse cannot alias mutable holders or weaken sensor provenance."""

from dataclasses import FrozenInstanceError

import numpy as np
import pytest

from core.contracts import ObservationSource
from core.motor import RotorForces, SaturationResult
from core.state import stationary_state
from simulation.motors import RotorState, RotorStepResult
from simulation.runner.assembly import PlantInput
from simulation.runner.sensor_context import SensorContext
from tests.unit.test_sensor_context import _committed_at_t0
from tools.sensor_boundary_candidate import (
    CandidateSensorContext,
    independent_input_snapshot,
    input_arrays,
)


def raw_input(count, dtype=float):
    values = np.arange(count, dtype=dtype)
    values[0] = -0.0
    flag = np.arange(count) % 2 == 0
    saturation = SaturationResult(values, values.copy(), flag, ~flag)
    step = RotorStepResult(RotorState(np.arange(count, dtype=float)), False, saturation)
    force = RotorForces(values, values + 1.0, -values, 3.0, -0.0, flag.copy(), ~flag)
    return step, force


@pytest.mark.parametrize("count", [1, 4, 8])
@pytest.mark.parametrize("dtype", [np.float32, np.float64])
def test_snapshot_preserves_values_and_owns_holders_and_array_metadata(count, dtype):
    step, forces = raw_input(count, dtype)
    new = PlantInput(step, forces, -1)
    snapshot = independent_input_snapshot(new)
    for a, b in zip(input_arrays(new), input_arrays(snapshot), strict=True):
        assert a.dtype == b.dtype and a.tobytes() == b.tobytes()
        assert a is not b
        assert np.shares_memory(a, b)
        with pytest.raises(ValueError):
            b.setflags(write=True)
    assert snapshot is not new
    assert snapshot.rotor_step is not new.rotor_step
    assert snapshot.rotor_step.state is not new.rotor_step.state
    assert snapshot.rotor_forces is not new.rotor_forces
    assert snapshot.rotor_step.saturation is not new.rotor_step.saturation
    before = snapshot.rotor_forces.thrust_N.tobytes()
    new.rotor_forces.thrust_N.shape = (count, 1)
    assert snapshot.rotor_forces.thrust_N.shape == (count,)
    new.rotor_forces.thrust_N.dtype = np.uint8
    assert snapshot.rotor_forces.thrust_N.dtype == dtype
    object.__setattr__(new.rotor_forces, "thrust_N", np.ones(count))
    assert snapshot.rotor_forces.thrust_N.tobytes() == before
    repaired = independent_input_snapshot(new)
    assert type(repaired) is PlantInput
    object.__setattr__(new.rotor_forces, "thrust_N", np.zeros(count))
    assert np.array_equal(repaired.rotor_forces.thrust_N, np.ones(count))


@pytest.mark.parametrize("readonly", [False, True])
def test_mutable_backing_retains_legacy_copy_path(readonly):
    step, forces = raw_input(4)
    held = PlantInput(step, forces, -1)
    injected = np.ones(4)
    injected.setflags(write=not readonly)
    object.__setattr__(held.rotor_forces, "thrust_N", injected)
    snapshot = independent_input_snapshot(held)
    assert not np.shares_memory(snapshot.rotor_forces.thrust_N, injected)
    injected.setflags(write=True)
    injected[:] = 42.0
    assert np.array_equal(snapshot.rotor_forces.thrust_N, np.ones(4))
    with pytest.raises(ValueError, match="source step"):
        object.__setattr__(held, "source_step_index", True)
        independent_input_snapshot(held)


@pytest.mark.parametrize("bad_speed", [float("nan"), -1.0])
def test_rotor_state_revalidation_is_preserved(bad_speed):
    step, forces = raw_input(4)
    held = PlantInput(step, forces, -1)
    object.__setattr__(held.rotor_step.state, "rotor_speed_radps", np.full(4, bad_speed))
    for factory in (
        lambda value: PlantInput(value.rotor_step, value.rotor_forces, -1),
        independent_input_snapshot,
    ):
        with pytest.raises(ValueError):
            factory(held)


@pytest.mark.parametrize("context_type", [SensorContext, CandidateSensorContext])
def test_context_preserves_ownership_and_provenance(context_type):
    step, forces = raw_input(4)
    held = PlantInput(step, forces, -1)
    committed = _committed_at_t0(stationary_state(altitude_m=2.0), held)
    acceleration = np.array([0.2, -0.1, 0.3])
    args = {
        "time_s": 0.0,
        "physics_step_index": 0,
        "dt_physics_s": 0.001,
        "committed_state": committed,
        "previous_held_plant_input": held,
        "acceleration_world_mps2": acceleration,
        "source": ObservationSource.ESTIMATED,
    }
    context = context_type(**args)
    assert context.previous_held_plant_input is not held
    for array in (
        *input_arrays(context.previous_held_plant_input),
        context.acceleration_world_mps2,
        context.state.position_world_m,
        context.state.attitude_wb,
        context.previous_held_plant_input.rotor_step.state.rotor_speed_radps,
    ):
        with pytest.raises(ValueError):
            array.setflags(write=True)
    acceleration[:] = 100.0
    object.__setattr__(held.rotor_step.state, "rotor_speed_radps", np.ones(4) * 900.0)
    object.__setattr__(held.rotor_forces, "thrust_N", np.ones(4) * 900.0)
    assert context.previous_held_plant_input.rotor_forces.thrust_N[0] == 0.0
    assert context.previous_held_plant_input.rotor_step.state.rotor_speed_radps[0] == 0.0
    assert np.array_equal(context.acceleration_world_mps2, [0.2, -0.1, 0.3])
    with pytest.raises(FrozenInstanceError):
        context.time_s = 1.0
    with pytest.raises(ValueError, match="source"):
        context_type(**(args | {"source": ObservationSource.IDEAL_BENCHMARK}))
    with pytest.raises(ValueError, match="preceding"):
        context_type(**(args | {"previous_held_plant_input": PlantInput(step, forces, 0)}))
    with pytest.raises(ValueError, match="exact physics step"):
        context_type(**(args | {"time_s": 0.001}))
    with pytest.raises(TypeError, match="scheduler"):
        context_type(**(args | {"committed_state": stationary_state()}))


def test_prepared_context_legacy_input_still_has_an_independent_copy():
    step, forces = raw_input(4)
    held = PlantInput(step, forces, -1)
    committed = _committed_at_t0(stationary_state(), held)
    context = CandidateSensorContext(
        0.0, 0, 0.001, committed, held, np.zeros(3), ObservationSource.ESTIMATED
    )
    assert context.previous_held_plant_input is not held
    object.__setattr__(held.rotor_forces, "thrust_N", np.ones(4) * 99.0)
    assert context.previous_held_plant_input.rotor_forces.thrust_N[0] == 0.0
