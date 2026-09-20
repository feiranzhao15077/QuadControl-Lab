"""Simulation layer skeleton: structure, interfaces and the scheduling mechanism (Phase 6-1).

WHAT THIS SUITE CHECKS
----------------------
Phase 6-1 delivers interfaces, data structures and the loop - no dynamics, no rotor
dynamics, no sensor physics wired to a controller. So the tests are about **boundaries and
mechanism**, not about flight behaviour:

* dependency direction (rules A1/A2): controllers never import simulation, and simulation
  never imports the verification layer;
* the simulation package has the seven modules the frozen design specifies;
* the clock is the only time source, time is monotonic, and no module reads a host clock;
* the scheduler's step order preserves causality and the zero-order hold;
* the data structures enforce their own contracts (frames, shapes, no negative squared
  speeds, honest defaults).

Numerical behaviour of the formal integrator, rotor lag and noise is deliberately **not**
tested here: those are the implementation phase's deliverables, and asserting them now
would be asserting code that does not exist.
"""

from __future__ import annotations

import ast
import pathlib

import numpy as np
import pytest

from core.state import QuadState
from simulation import SimulationClock
from simulation.clock import ClockError, SimulationStep
from simulation.environment import EnvironmentForces, NoDisturbance, disturbance_is_zero
from simulation.integrator import (
    STATE_DIMENSION,
    ExplicitEulerIntegrator,
    IntegratorStepResult,
)
from simulation.motors import MotorCommandError, RotorCommand, RotorState
from simulation.runner import SimulationLog, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks, SimulationScheduler
from simulation.sensors import IdealImu, ImuMeasurement
from tests.source_scan import executable_source, imported_modules

pytestmark = pytest.mark.unit

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SIMULATION_DIR = REPO_ROOT / "simulation"

#: The seven modules the frozen architecture (D-063) specifies, and the reason each exists.
EXPECTED_MODULES = (
    "dynamics",
    "motors",
    "sensors",
    "integrator",
    "scheduler",
    "runner",
    "environment",
)

#: Names that only appear when a host clock is consulted. ``time_s`` / ``dt_*`` are
#: simulated-time *parameters* and must not be confused with reading a clock, so the scan
#: looks for calls, not for the word "time".
WALL_CLOCK_CALLS = (
    "time.time(",
    "time.monotonic(",
    "time.perf_counter(",
    "time.process_time(",
    "datetime.now(",
    "datetime.utcnow(",
    "datetime.today(",
)


def simulation_files() -> list[pathlib.Path]:
    return sorted(SIMULATION_DIR.rglob("*.py"))


def level_state(
    *, position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0)
) -> QuadState:
    return QuadState(
        position_world_m=np.array(position, dtype=float),
        velocity_world_mps=np.array(velocity, dtype=float),
        attitude_wb=np.array(quaternion, dtype=float),
        angular_velocity_body_radps=np.zeros(3, dtype=float),
    )


def hover_vector() -> np.ndarray:
    """A level, motionless 13-dimensional state vector."""
    return level_state().as_vector()


# ===========================================================================
# 1. Dependency direction (A1 / A2 / the verification boundary)
# ===========================================================================
def test_dependency__controllers_never_import_simulation() -> None:
    """A1/A2: the control layer must not depend on the layer above it.

    The scheduler calls the controllers; the controllers must not import the scheduler.
    Checked as imports rather than as text, so a docstring that names ``simulation`` while
    explaining the rule cannot trip it.
    """
    offenders: list[str] = []
    for path in sorted((REPO_ROOT / "controllers").rglob("*.py")):
        for module in imported_modules(path):
            if module == "simulation" or module.startswith("simulation."):
                offenders.append(f"{path.name} imports {module}")
    assert offenders == []


def test_dependency__simulation_does_not_import_the_verification_layer() -> None:
    """The formal layer must not reach for ``experiments/``.

    The verification layer's value is that it checks the controllers by an independent
    path. If the formal simulation reused it, the two would share an implementation and a
    single defect could hold in both at once.
    """
    offenders: list[str] = []
    for path in simulation_files():
        for module in imported_modules(path):
            if module == "experiments" or module.startswith("experiments."):
                offenders.append(f"{path.name} imports {module}")
    assert offenders == []


def test_dependency__simulation_does_not_restate_frozen_physics() -> None:
    """Runtime imports of frozen layers appear only at their approved call sites.

    ``TYPE_CHECKING``-guarded imports are excluded and are legitimate: the aggregator names
    ``StateDerivative`` in annotations. Phase 6-3-b deliberately permits exactly one runtime
    dependency here: ``simulation/motors`` requests the existing ``core.motor`` saturation
    interface rather than restating physical limits.
    """
    offenders: list[str] = []
    for path in simulation_files():
        for module in imported_modules(path, runtime_only=True):
            if module == "core.dynamics" and path != SIMULATION_DIR / "dynamics" / "model.py":
                offenders.append(f"{path.name} imports {module} outside simulation/dynamics")
            if module == "core.mixer":
                offenders.append(f"{path.name} imports {module}")
            if module == "core.motor" and path not in (
                SIMULATION_DIR / "motors" / "model.py",
                SIMULATION_DIR / "runner" / "assembly.py",
            ):
                offenders.append(
                    f"{path.name} imports {module} outside approved motor call sites"
                )
    assert offenders == []


def test_dependency__simulation_imports_only_allowed_layers() -> None:
    """Every **runtime** import in ``simulation/`` is third-party, stdlib, or allowed.

    Allowed layers are the approved ``core`` call sites and the ``simulation`` package
    itself. The stricter test above pins each frozen physics import to its owning module.
    """
    allowed_prefixes = (
        "simulation",
        "core.state",
        "core.params",
        "core.motor",
        "core.dynamics",
        "core.contracts",
        "controllers",
    )
    offenders: list[str] = []
    for path in simulation_files():
        for module in imported_modules(path, runtime_only=True):
            root = module.split(".")[0]
            if root in ("numpy", "typing", "dataclasses", "collections", "math", "__future__"):
                continue
            if module.startswith(allowed_prefixes):
                continue
            offenders.append(f"{path.name} imports {module}")
    assert offenders == []


# ===========================================================================
# 2. Package structure
# ===========================================================================
@pytest.mark.parametrize("name", EXPECTED_MODULES)
def test_structure__module_exists_with_a_public_interface(name: str) -> None:
    """The seven modules D-063 froze are present, importable, and export something."""
    package = SIMULATION_DIR / name
    assert (package / "__init__.py").is_file(), f"simulation/{name} is not a package"
    module = __import__(f"simulation.{name}", fromlist=["__all__"])
    assert getattr(module, "__all__", None), f"simulation.{name} declares no public interface"


def test_structure__no_gitkeep_placeholders_remain() -> None:
    """A directory tracked by a placeholder is a directory with no code."""
    assert list(SIMULATION_DIR.rglob(".gitkeep")) == []


def test_structure__every_simulation_module_is_type_annotated_at_the_boundaries() -> None:
    """Public callables carry annotations, so mypy can check the seams between layers."""
    untyped: list[str] = []
    for path in simulation_files():
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                if node.name.startswith("_"):
                    continue
                has_return = node.returns is not None
                args = [a for a in node.args.args if a.arg not in ("self", "cls")]
                all_args_typed = all(a.annotation is not None for a in args)
                if not (has_return and all_args_typed):
                    untyped.append(f"{path.name}:{node.name}")
    assert untyped == []


# ===========================================================================
# 3. Time: the clock is the only source, and it is monotonic
# ===========================================================================
def test_clock__derives_step_counts_from_the_periods() -> None:
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.01, duration_s=0.1
    )
    assert clock.control_every_steps == 10
    assert clock.sensor_every_steps == 10
    assert clock.total_steps == 100
    assert clock.time_s == 0.0
    assert clock.step_index == 0


def test_clock__advance_is_monotonic_and_exactly_one_period_per_step() -> None:
    clock = SimulationClock(
        dt_physics_s=0.002, dt_control_s=0.02, dt_sensor_s=0.02, duration_s=0.02
    )
    times = [clock.time_s]
    while not clock.finished:
        clock.advance()
        times.append(clock.time_s)
    deltas = np.diff(np.array(times))
    assert np.all(deltas > 0.0)
    assert np.allclose(deltas, 0.002, rtol=1e-12, atol=0.0)
    # Step size stays exactly constant rather than accumulating `index * dt` rounding.
    assert len(set(np.round(deltas, 15))) == 1


def test_clock__rejects_a_period_that_does_not_divide_the_physics_step() -> None:
    """A non-integer ratio would silently change which cycle acts on stale data."""
    with pytest.raises(ClockError, match="integer multiple"):
        SimulationClock(
            dt_physics_s=0.001, dt_control_s=0.0035, dt_sensor_s=0.01, duration_s=0.1
        )


def test_clock__rejects_non_positive_inputs() -> None:
    for kwargs in (
        {"dt_physics_s": 0.0, "dt_control_s": 0.01, "dt_sensor_s": 0.01, "duration_s": 1.0},
        {"dt_physics_s": 0.001, "dt_control_s": 0.0, "dt_sensor_s": 0.01, "duration_s": 1.0},
        {"dt_physics_s": 0.001, "dt_control_s": 0.01, "dt_sensor_s": 0.0, "duration_s": 1.0},
        {"dt_physics_s": 0.001, "dt_control_s": 0.01, "dt_sensor_s": 0.01, "duration_s": 0.0},
    ):
        with pytest.raises(ClockError):
            SimulationClock(**kwargs)


def test_clock__refuses_to_advance_past_the_configured_duration() -> None:
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.01, duration_s=0.002
    )
    clock.advance()
    clock.advance()
    assert clock.finished
    with pytest.raises(ClockError, match="finished"):
        clock.advance()


def test_clock__current_step_reports_the_time_at_the_start_of_the_step() -> None:
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.01, duration_s=0.01
    )
    first = clock.current_step()
    assert isinstance(first, SimulationStep)
    assert (first.step_index, first.time_s, first.dt_physics_s) == (0, 0.0, 0.001)
    clock.advance()
    second = clock.current_step()
    assert (second.step_index, second.time_s) == (1, 0.001)


def test_time__no_module_reads_a_host_clock() -> None:
    """``forbid_wall_clock`` is a platform rule: simulated time is step_index * dt.

    The scan looks for host-clock **calls** in executable source, so a parameter named
    ``time_s`` and a docstring explaining the rule are both correctly ignored.
    """
    offenders: list[str] = []
    for path in simulation_files():
        source = executable_source(path)
        for call in WALL_CLOCK_CALLS:
            if call in source:
                offenders.append(f"{path.name} calls {call}")
        if "import time" in source or "import datetime" in source:
            offenders.append(f"{path.name} imports a host clock module")
    assert offenders == []


# ===========================================================================
# 4. Scheduler: order, causality, zero-order hold
# ===========================================================================
def test_scheduler__invokes_the_layers_in_the_frozen_order() -> None:
    """sensor -> control -> dynamics, every step, with the slower loops on their boundaries."""
    events: list[str] = []

    def on_sensor(step: SimulationStep, state: np.ndarray) -> int:
        del state
        events.append(f"sensor@{step.step_index}")
        return step.step_index

    def on_control(step: SimulationStep, payload: object | None) -> None:
        events.append(f"control@{step.step_index}<-{payload}")
        return None

    def on_dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del state, command
        events.append(f"dynamics@{step.step_index}")
        return np.zeros(STATE_DIMENSION)

    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.002, dt_sensor_s=0.002, duration_s=0.004
    )
    hooks = SchedulerHooks(
        on_sensor=on_sensor, on_control=on_control, on_dynamics=on_dynamics
    )
    scheduler = SimulationScheduler(clock=clock, integrator=ExplicitEulerIntegrator())
    scheduler.run(initial_state=hover_vector(), hooks=hooks)

    assert events == [
        "sensor@0",
        "control@0<-0",
        "dynamics@0",
        "dynamics@1",
        "sensor@2",
        "control@2<-2",
        "dynamics@2",
        "dynamics@3",
    ]


def test_scheduler__control_receives_the_most_recent_sample_not_the_future_one() -> None:
    """Causality: a decision may only use information available before it."""
    seen: list[tuple[int, object]] = []

    def on_control(step: SimulationStep, payload: object | None) -> None:
        seen.append((step.step_index, payload))
        return None

    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.002, dt_sensor_s=0.002, duration_s=0.006
    )
    hooks = SchedulerHooks(
        on_sensor=lambda step, state: f"sample-at-{step.time_s}",
        on_control=on_control,
        on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION),
    )
    SimulationScheduler(clock=clock, integrator=ExplicitEulerIntegrator()).run(
        initial_state=hover_vector(), hooks=hooks
    )
    # The sample taken at cycle 0 is the one cycle 0 decides on; a decision is never made
    # against a sample that a later step would produce.
    assert seen[0] == (0, "sample-at-0.0")
    assert seen[1] == (2, "sample-at-0.002")


def test_scheduler__holds_the_command_across_steps_until_the_next_control_step() -> None:
    """Zero-order hold (AC-24): the command does not change between control updates."""
    commands: list[object] = []
    produced: list[int] = []

    def on_control(step: SimulationStep, payload: object | None) -> object:
        del payload
        produced.append(step.step_index)
        return f"cmd-{step.step_index}"

    def on_dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, state
        commands.append(command)
        return np.zeros(STATE_DIMENSION)

    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.003, dt_sensor_s=0.003, duration_s=0.006
    )
    hooks = SchedulerHooks(on_control=on_control, on_dynamics=on_dynamics)
    SimulationScheduler(clock=clock, integrator=ExplicitEulerIntegrator()).run(
        initial_state=hover_vector(), hooks=hooks
    )
    assert produced == [0, 3]
    assert commands == ["cmd-0", "cmd-0", "cmd-0", "cmd-3", "cmd-3", "cmd-3"]


def test_scheduler__runs_without_sensor_or_control_callbacks() -> None:
    """The framework is usable before either exists, which is the point of Phase 6-1."""
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.01, duration_s=0.003
    )
    scheduler = SimulationScheduler(clock=clock, integrator=ExplicitEulerIntegrator())
    outcomes = scheduler.run(
        initial_state=hover_vector(),
        hooks=SchedulerHooks(
            on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
        ),
    )
    assert len(outcomes) == 3
    assert all(not o.sampled and not o.controlled for o in outcomes)


def test_scheduler__refuses_a_clock_that_has_already_advanced() -> None:
    """Reusing a clock would continue an earlier run and make the time series ambiguous."""
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.01, duration_s=0.004
    )
    scheduler = SimulationScheduler(clock=clock, integrator=ExplicitEulerIntegrator())
    hooks = SchedulerHooks(
        on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
    )
    scheduler.run(initial_state=hover_vector(), hooks=hooks)
    with pytest.raises(ValueError, match="fresh clock"):
        scheduler.run(initial_state=hover_vector(), hooks=hooks)


# ===========================================================================
# 5. Integrator interface
# ===========================================================================
def test_integrator__advances_a_constant_derivative_exactly() -> None:
    """Euler on a constant slope is exact, so the plumbing is testable by hand."""
    integrator = ExplicitEulerIntegrator(renormalise_quaternion=False)
    state = hover_vector()
    state[3:6] = np.array([1.0, 0.0, 0.0])
    slope = np.zeros(STATE_DIMENSION)
    slope[0] = 2.0
    result = integrator.step(derivative=lambda x: slope, state=state, dt_s=0.5)
    assert isinstance(result, IntegratorStepResult)
    assert result.state[0] == pytest.approx(1.0, rel=1e-15)


def test_integrator__reports_quaternion_drift_before_and_after_renormalisation() -> None:
    integrator = ExplicitEulerIntegrator(renormalise_quaternion=True)
    state = np.zeros(STATE_DIMENSION)
    state[6] = 1.0
    slope = np.zeros(STATE_DIMENSION)
    slope[6] = 0.5  # deliberately push the quaternion off the unit sphere
    result = integrator.step(derivative=lambda x: slope, state=state, dt_s=0.1)
    assert result.quaternion_norm_error_before > 0.0
    assert result.quaternion_norm_error_after == pytest.approx(0.0, abs=1e-15)
    assert float(np.linalg.norm(result.state[6:10])) == pytest.approx(1.0, rel=1e-15)


def test_integrator__rejects_a_malformed_state_or_derivative() -> None:
    integrator = ExplicitEulerIntegrator()
    with pytest.raises(ValueError, match="13 components"):
        integrator.step(derivative=lambda x: np.zeros(STATE_DIMENSION), state=np.zeros(3), dt_s=0.1)
    with pytest.raises(ValueError, match="derivative must have"):
        integrator.step(derivative=lambda x: np.zeros(4), state=hover_vector(), dt_s=0.1)
    with pytest.raises(ValueError, match="dt_s"):
        integrator.step(
            derivative=lambda x: np.zeros(STATE_DIMENSION), state=hover_vector(), dt_s=0.0
        )


def test_integrator__result_state_is_read_only() -> None:
    integrator = ExplicitEulerIntegrator()
    result = integrator.step(
        derivative=lambda x: np.zeros(STATE_DIMENSION), state=hover_vector(), dt_s=0.1
    )
    with pytest.raises((ValueError, TypeError)):
        result.state[0] = 99.0


# ===========================================================================
# 6. Data-structure contracts
# ===========================================================================
def test_motors__command_is_squared_speed_and_may_not_be_negative() -> None:
    """A negative component means the allocation should have failed, not that it be clipped."""
    command = RotorCommand(rotor_speed_squared_radps2=np.array([1.0, 4.0, 9.0, 16.0]))
    assert command.rotor_speed_radps == pytest.approx(np.array([1.0, 2.0, 3.0, 4.0]))
    with pytest.raises(MotorCommandError, match="cannot be negative"):
        RotorCommand(rotor_speed_squared_radps2=np.array([1.0, -1.0, 1.0, 1.0]))
    two_rotors = RotorCommand(rotor_speed_squared_radps2=np.array([1.0, 1.0]))
    assert two_rotors.rotor_count == 2


def test_motors__state_round_trips_between_speed_and_squared_speed() -> None:
    state = RotorState(rotor_speed_radps=np.array([1.0, 2.0, 3.0, 4.0]))
    assert state.rotor_speed_squared_radps2 == pytest.approx(np.array([1.0, 4.0, 9.0, 16.0]))
    assert RotorState.at_rest().rotor_speed_radps == pytest.approx(np.zeros(4))


def test_environment__v1_disturbance_channel_is_identically_zero() -> None:
    """Stating "no disturbance" explicitly beats leaving a reader to infer it."""
    forces = NoDisturbance().forces(state=level_state(), time_s=0.0)
    assert isinstance(forces, EnvironmentForces)
    assert disturbance_is_zero(forces)
    assert forces.force_world_N == pytest.approx(np.zeros(3))
    assert forces.torque_body_Nm == pytest.approx(np.zeros(3))


def test_environment__recorded_disturbance_is_read_only() -> None:
    forces = NoDisturbance().forces(state=level_state(), time_s=0.0)
    with pytest.raises((ValueError, TypeError)):
        forces.force_world_N[0] = 1.0


# ===========================================================================
# 7. Sensors
# ===========================================================================
def test_sensors__accelerometer_reads_specific_force_not_acceleration() -> None:
    """A level, non-accelerating vehicle measures +g along body z, not zero.

    This is the classic IMU convention error: an accelerometer measures specific force
    ``R^T (a - g_w)``, so a vehicle sitting still under gravity reads its own support
    force. Getting it wrong flips the sign of gravity in the measurement and looks
    plausible in a plot.
    """
    imu = IdealImu(gravity_mps2=9.80665)
    measurement = imu.sample(state=level_state(), time_s=0.0)
    assert measurement.specific_force_body_mps2 == pytest.approx(
        np.array([0.0, 0.0, 9.80665]), rel=1e-12
    )
    assert measurement.angular_velocity_body_radps == pytest.approx(np.zeros(3))


def test_sensors__free_fall_reads_zero_specific_force() -> None:
    """In free fall there is no support force, so the accelerometer reads zero."""
    imu = IdealImu(gravity_mps2=9.80665)
    measurement = imu.sample(
        state=level_state(),
        time_s=0.0,
        acceleration_world_mps2=np.array([0.0, 0.0, -9.80665]),
    )
    assert measurement.specific_force_body_mps2 == pytest.approx(np.zeros(3), abs=1e-12)


def test_sensors__zero_noise_is_exactly_transparent_and_consumes_no_randomness() -> None:
    """`std = 0` must not draw from the generator.

    If it did, the same seed would yield different noise sequences depending on an
    unrelated setting, and two runs that should be comparable would silently diverge.
    """
    imu = IdealImu(gyro_noise_std_radps=0.0, accel_noise_std_mps2=0.0, bias_random_walk=0.0)
    assert not imu.noise_enabled
    state = level_state()
    first = imu.sample(state=state, time_s=0.0)
    for _ in range(50):
        imu.advance_bias(dt_s=0.001)
    later = imu.sample(state=state, time_s=0.05)
    assert first.angular_velocity_body_radps == pytest.approx(later.angular_velocity_body_radps)
    assert imu.gyro_bias_radps == pytest.approx(np.zeros(3))


def test_sensors__noise_is_deterministic_for_a_given_seed() -> None:
    """Same seed, same sequence - and a different seed changes it."""
    state = level_state()

    def sequence(seed: int) -> list[float]:
        imu = IdealImu(gyro_noise_std_radps=0.01, random_seed=seed)
        return [
            float(imu.sample(state=state, time_s=i * 0.01).angular_velocity_body_radps[0])
            for i in range(5)
        ]

    assert sequence(7) == sequence(7)
    assert sequence(7) != sequence(8)


def test_sensors__bias_is_sensor_state_and_resets_explicitly() -> None:
    imu = IdealImu(bias_random_walk=0.1, random_seed=3)
    for _ in range(20):
        imu.advance_bias(dt_s=0.001)
    assert np.any(imu.gyro_bias_radps != 0.0)
    imu.reset()
    assert imu.gyro_bias_radps == pytest.approx(np.zeros(3))


def test_sensors__measurement_validates_its_own_shape_and_finiteness() -> None:
    with pytest.raises(ValueError, match="3 components"):
        ImuMeasurement(
            time_s=0.0,
            angular_velocity_body_radps=np.zeros(2),
            specific_force_body_mps2=np.zeros(3),
        )
    with pytest.raises(ValueError, match="non-finite"):
        ImuMeasurement(
            time_s=0.0,
            angular_velocity_body_radps=np.array([np.nan, 0.0, 0.0]),
            specific_force_body_mps2=np.zeros(3),
        )


def test_sensors__negative_noise_parameters_are_rejected() -> None:
    with pytest.raises(ValueError, match="must be finite and >= 0"):
        IdealImu(gyro_noise_std_radps=-1.0)


# ===========================================================================
# 8. Runner and log
# ===========================================================================
def make_spec(**overrides) -> SimulationSpec:
    values = {
        "dt_physics_s": 0.001,
        "dt_control_s": 0.01,
        "dt_sensor_s": 0.01,
        "duration_s": 0.01,
    }
    values.update(overrides)
    return SimulationSpec(**values)


def test_runner__produces_one_outcome_per_physics_step_and_a_monotonic_log() -> None:
    runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
    log = runner.run(
        spec=make_spec(duration_s=0.01),
        initial_state=hover_vector(),
        hooks=SchedulerHooks(
            on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
        ),
    )
    assert isinstance(log, SimulationLog)
    assert log.steps == 10
    assert log.is_time_monotonic
    assert log.time_s[0] == pytest.approx(0.0)
    assert log.final_state.shape == (STATE_DIMENSION,)


def test_runner__log_rows_are_scalars() -> None:
    runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
    log = runner.run(
        spec=make_spec(duration_s=0.003),
        initial_state=hover_vector(),
        hooks=SchedulerHooks(
            on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
        ),
    )
    rows = log.to_rows()
    assert len(rows) == 3
    for row in rows:
        assert all(not isinstance(v, np.ndarray) for v in row.values())


def test_runner__provenance_is_reported_absent_when_not_supplied() -> None:
    """A run that cannot be reproduced must not look complete."""
    runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
    log = runner.run(
        spec=make_spec(duration_s=0.002),
        initial_state=hover_vector(),
        hooks=SchedulerHooks(
            on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
        ),
    )
    assert not log.provenance_complete

    complete = runner.run(
        spec=make_spec(duration_s=0.002),
        initial_state=hover_vector(),
        hooks=SchedulerHooks(
            on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
        ),
        quad_params_sha256="a" * 64,
        simulation_params_sha256="b" * 64,
        git_commit="deadbee",
    )
    assert complete.provenance_complete


def test_runner__rejects_a_malformed_initial_state() -> None:
    runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
    with pytest.raises(ValueError, match="13 components"):
        runner.run(
            spec=make_spec(),
            initial_state=np.zeros(6),
            hooks=SchedulerHooks(
                on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
            ),
        )


def test_runner__does_not_mutate_the_callers_initial_state() -> None:
    runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
    initial = hover_vector()
    original = initial.copy()
    slope = np.zeros(STATE_DIMENSION)
    slope[0] = 1.0
    runner.run(
        spec=make_spec(duration_s=0.002),
        initial_state=initial,
        hooks=SchedulerHooks(on_dynamics=lambda step, state, command: slope),
    )
    assert np.array_equal(initial, original)


def test_runner__two_identical_runs_are_bit_identical() -> None:
    """Determinism: the clock owns time and nothing reads a host clock."""

    def once() -> np.ndarray:
        runner = SimulationRunner(integrator=ExplicitEulerIntegrator())
        log = runner.run(
            spec=make_spec(duration_s=0.01),
            initial_state=hover_vector(),
            hooks=SchedulerHooks(
                on_dynamics=lambda step, state, command: np.zeros(STATE_DIMENSION)
            ),
        )
        return np.array([o.state for o in log.outcomes])

    assert np.array_equal(once(), once())


def test_runner__spec_validates_its_periods() -> None:
    with pytest.raises(ValueError, match="must be positive and finite"):
        make_spec(dt_physics_s=0.0)
