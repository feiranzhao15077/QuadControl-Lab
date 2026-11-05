# D-069 ESTIMATED Attitude Inner Loop Formal Plant Boundary

_Phase 1 architecture freeze for a future estimated-feedback formal-plant experiment — 2026-09-24_

| Field | Value |
| --- | --- |
| **Decision status** | Frozen for Phase 1 design; implementation pending human review |
| **Scope** | Attitude and angular velocity inner loop only |
| **Existing baseline** | `IDEAL_BENCHMARK` behavior and artifacts remain unchanged |
| **Runtime implementation** | Not implemented by this decision |

---

## 📋 Context and current evidence

The formal [V1 closed-loop runner](../../simulation/runner/closed_loop.py) requires an
`IDEAL_BENCHMARK` observation. The separate
[attitude observation path](../../experiments/simulation/observation_inner_loop.py)
connects `IdealImu`, `MinimalAttitudeEstimator`, a partial `ControllerObservation`,
`ConsumerObservationAdapter`, and the existing attitude/rate controller. The
[comparison harness](../../experiments/simulation/estimated_inner_loop.py) records
`state_was_integrated=False`. It does not show estimated feedback driving the formal
plant. [D-067](D-067-proposal.md) and [D-068](D-068-proposal.md) describe the field
and consumer validity contracts; their decision reviews remain pending despite later
implementations.

This decision fixes the information and scheduling boundaries for the first formal
plant experiment. It neither changes runtime behavior nor claims flight performance.

| Earlier document | Current interpretation |
| --- | --- |
| [D-067 proposal](D-067-proposal.md) | Decision review is pending; field-level validity and its complete-only adapter are implemented |
| [D-068 proposal](D-068-proposal.md) | Decision review is pending; consumer requirements and adapter are implemented |
| [Consumer validity design](../estimation/phase6_6_6_consumer_validity_design.md) | Its future-tense adapter descriptions are a historical design snapshot |
| [Attitude enable design](../estimation/phase6_6_7_attitude_inner_loop_enable_design.md) | Its statements that the adapter and controller connection are missing are outdated; formal-plant feedback remains missing |
| [Estimation status](../estimation/phase6_estimation_status.md) | Synchronized to distinguish standalone controller connection from formal-plant integration |

## 🧱 Initialization Contract

At `t_0`, before any sensor or controller event, the assembly supplies an explicit
initial rotor/actuator discrete state. Initialization proceeds in this order:

1. Purely construct the initial `PlantInput` from that initial discrete state,
   without calling the actuator update or using a controller command.
2. Use that already constructed input to evaluate the existing dynamics authority
   at committed `x_0, t_0`, without calling the integrator.
3. Take the World ENU linear-acceleration component of that derivative for the
   first sensor context.

Neither construction nor evaluation advances integrated state, actuator internal
state, sensor or estimator state, RNG, controller state, clock, logger, or any other
discrete simulation state. Neither creates a control output, commits a state, or
generates a hidden physics step. If the initial state cannot define a valid held
input or finite acceleration, the run fails before the first measurement.

The first controller output is produced **after** the `t_0` sensor event. It cannot
be used to initialize that event, substituted for the initial actuator state, or
treated as a command that occurred before `t_0`. No future committed state or RK4
stage state may enter the first measurement.

For `k > 0`, the sensor at `t_k` reads committed `x_k` and the plant input held during
`[t_(k-1), t_k)`. The dynamics authority evaluates acceleration at `x_k, t_k` using
that previous held input. A command chosen by the control event at `t_k` only affects
the subsequent plant-input update and integration. This preserves the scheduler's
sensor → control → plant-input → RK4 order.

```mermaid
sequenceDiagram
    accTitle: Estimated Sensor and Plant Event Order
    accDescr: On scheduled sensor and control events, a sensor uses committed state and the preceding held plant input before any current controller command can affect the plant.

    participant scheduler as Simulation scheduler
    participant dynamics as Plant dynamics
    participant assembly as Experiment assembly
    participant sensor as IMU
    participant estimator as Estimator
    participant controller as Controller
    participant plant as Plant and RK4

    opt Sensor event at t_k
        scheduler->>dynamics: Purely evaluate x_k with previous held input
        dynamics-->>scheduler: World-frame acceleration at t_k
        scheduler->>assembly: SensorContext with x_k and sample_step_index
        assembly->>sensor: Sample from context
        sensor-->>assembly: ImuMeasurement at t_k
        assembly->>estimator: Initialize or update from measurement
        estimator-->>assembly: ESTIMATED observation
    end
    opt Control event at t_k
        scheduler->>assembly: Control event and held sensor payload
        assembly->>assembly: Validate source, times, index, required fields
        assembly->>controller: Accepted attitude and rate view
        controller-->>plant: Command through mixer and actuator
    end
    plant-->>scheduler: Commit x_(k+1)
```

## 📦 Sensor Context Contract

An immutable `SimulationContext` or narrower `SensorContext` transports the sensor
boundary data as one coherent snapshot. It contains at least:

| Field | Meaning and owner |
| --- | --- |
| `time_s` | `SimulationClock` time at the sample event |
| `sample_step_index` | Non-negative integer physics step index supplied by the scheduler at the sensor event |
| `state` | Read-only committed `x_k`, owned by scheduler |
| `previous_held_plant_input` | Input valid over the preceding physics interval, or the explicit initialization input at `t_0` |
| `acceleration_world_mps2` | Finite World ENU linear acceleration evaluated by the existing plant/dynamics authority at `x_k, time_s` with that input |

The context keeps state, input, acceleration, step index, and timestamp paired. The experiment
composition boundary supplies the sensor from this context, using the current
`IdealImu.sample` contract where possible; this decision does not require changing
the sensor model or adding a growing list of scheduler callback parameters. The
estimator/provider receives only `ImuMeasurement`, never the context, truth state,
rotor state, wrench, or dynamics derivative.

Missing, mismatched, non-finite, or temporally inconsistent context fails explicitly
before sampling. `IdealImu`'s optional zero-acceleration default is not permitted
for this dynamic formal-plant path. Sensor sampling and any sensor bias update occur
only at their designated discrete events. The acceleration evaluation is read-only
and uses no second rigid-body formula.

## 🔒 Pure Dynamics Evaluation Boundary

Both the additional committed-state acceleration evaluation and every RK4 stage
evaluation are derivative calculations only. Neither may advance sensor state,
estimator state, RNG state, clock, logger, controller state, actuator discrete state,
or any other discrete simulation state. The additional evaluation must not invoke
the integrator, commit a state, trigger a sensor/control/plant event, or create a
hidden simulation step. Only the scheduled integration commits `x_(k+1)`; only the
scheduled discrete callbacks may update their respective states.

## ⏱️ Observation Freshness Policy

For this first phase, `SimulationClock` requires sensor and control periods to be
integer multiples of the physics period. At each sensor event the scheduler supplies
`sample_step_index` from its current physics step. The experiment's held sensor
payload pairs that integer with the resulting `ImuMeasurement` timestamp and
`ControllerObservation`; the shared observation contract remains unchanged. When
sensor and control events do not coincide, the experiment composition boundary
checks this held payload before calling the controller.
No step index is inferred by rounding a floating-point timestamp.

Let `M = sensor_every_steps = dt_sensor_s / dt_physics_s`, validated as a positive
integer by `SimulationClock`. At a control event with current step index `c`, require
an integer sample index `s` with `0 <= s <= c` and `s % M == 0`. Require exact
`ImuMeasurement.time_s == ControllerObservation.timestamp == s * dt_physics_s`,
where the product uses the clock's timestamp rule. Require the observation timestamp
to be finite, non-negative, and no later than current simulation time. No implicit
rounding or tolerance may turn an off-grid timestamp into a valid sample. The age
condition is `c - s <= M - 1`, equivalent on this grid to a maximum age of
`dt_sensor_s - dt_physics_s`. At a coincident sensor/control event, the new sample
has age zero.

Only the observation actually consumed by a control event is checked for staleness.
If a missed sensor event is followed by a fresh observation before the next control
event, that control event checks the fresh observation; this policy does not claim
that every missed sensor event necessarily terminates a run.

Before consumption, the composition boundary checks source, both timestamps,
`sample_step_index`, and the required fields. It requires `source=ESTIMATED` and
valid `attitude` and `angular_velocity` for `ATTITUDE_INNER_LOOP`. The partial observation's
aggregate `validity=False` and invalid position/velocity remain unchanged; they do
not constitute a rejection for this consumer. Missing observation, bad timestamp,
invalid sample index, excessive age, wrong source, or invalid required field rejects
the experiment step **before** the controller or plant advances. The first-phase
experiment then terminates with an explicit diagnostic. It does not hold a stale
observation, reuse a previous command as an error policy, or fall back to
`IDEAL_BENCHMARK`.

This fail-fast rule belongs to the formal experiment assembly. It does not change
the source-neutral `ConsumerObservationAdapter` or existing V1 benchmark runner.

## 🔀 Runner Compatibility and Dependency Contract

The existing `IDEAL_BENCHMARK` baseline remains available with its current behavior.
The future `ESTIMATED_ATTITUDE_LOOP` name denotes an explicit **run mode**; its
`ControllerObservation.source` remains `ESTIMATED`, not a new observation-source
value. Each run selects one mode at construction and records that mode and source.
There is no runtime source switch or fallback.

Both modes use the same controller law, mixer, actuator policy, rotor/motor mapping,
formal plant, and RK4 implementation with the same injected configuration. Separate
runs construct fresh stateful instances. Only observation production and its
consumer gate differ. The established benchmark path must pass its existing
regression checks unchanged before the new mode is considered usable.

`experiments` is the composition root and may import both `simulation` and
`estimation`. `estimation` consumes measurement and observation contracts from
`core/contracts`; it does **not** import `simulation` or controllers. `simulation`
supplies time, context, sensor and plant boundaries and must not import an estimator
implementation. `controllers` consume the accepted `QuadState` view and do not
inspect source metadata or import simulation.

## 🧪 First Experiment Boundary

The initial comparison permits only the attitude/angular-velocity inner loop, zero
sensor noise and bias random walk, no disturbance, a fixed initial condition,
fixed seed, and short duration. The initial measurement must satisfy the existing
gravity-dominated estimator initialization condition; yaw remains the estimator's
explicit zero-yaw datum. Both modes receive the same initial truth, reference,
parameters, time steps, environment, and controller configuration.

Excluded from this phase: EKF, position controller, velocity or position estimation,
wind model, production sensor latency/dropout, real sensor model, HIL, hardware
validation, gain changes, and edits to existing result artifacts.

## 🚧 Implementation Gap and Review Gate

No production `SimulationContext`/`SensorContext` transport or `t_0` initial-input
evaluation exists yet. The current sensor callback receives only `step` and
committed state. Formal estimated-runner composition, freshness rejection, and
integrated estimated-feedback results are also absent. The companion
[validation plan](../estimation/phase6_estimated_formal_plant_validation_plan.md)
specifies tests for future implementation. This ADR freezes the intended interfaces
only; implementation starts after human review of this document and its diff.
