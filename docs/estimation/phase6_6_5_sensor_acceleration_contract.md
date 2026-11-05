# Phase 6-6-5 Sensor Acceleration Contract

_Design contract for supplying dynamic IMU specific-force inputs without modifying the sensor model or duplicating vehicle dynamics — 2026-09-20_

---

## 📋 1. Scope and status

This document closes the design description of the acceleration handoff required before
an `ESTIMATED` observation provider can be placed in the formal simulation runner.

| Status | Item |
| --- | --- |
| **Frozen** | Sensor models produce `ImuMeasurement`, not `QuadState` |
| **Frozen** | Estimators consume measurements and produce observations |
| **Frozen** | Estimators do not read truth or reimplement dynamics |
| **Design frozen by D-069** | Immutable context carries committed state, previous held input, timestamp, and world acceleration |
| **Not implemented** | Scheduler callback changes, runner wiring, and dynamic estimated feedback |

No sensor implementation is changed by this document. The later
[D-069 architecture decision](../architecture/D-069-estimated-attitude-formal-plant-boundary.md)
freezes the handoff, initialization, and freshness rules for the first formal-plant
experiment. Runtime wiring remains unimplemented.

## 🎯 2. Required physical meaning

The accelerometer channel measures body-frame specific force, not world-frame linear
acceleration. The existing sensor model uses the following semantic sequence:

1. obtain world-frame linear acceleration `a_w` at the committed simulation state
2. subtract world-frame gravity `g_w`
3. rotate the result into Body FLU
4. emit `specific_force_body_mps2` inside `ImuMeasurement`

The acceleration input therefore has an explicit contract:

| Quantity | Frame | Meaning |
| --- | --- | --- |
| `acceleration_world_mps2` | World ENU | Linear acceleration of the committed vehicle state |
| `gravity_world_mps2` | World ENU | Environment gravity used by the sensor model |
| `specific_force_body_mps2` | Body FLU | Sensor output after gravity subtraction and rotation |

The sensor model owns measurement noise and sensor bias. It does not derive rigid-body
acceleration from a second set of equations.

## 🔗 3. Data-flow boundary

The required one-way data flow is:

```mermaid
flowchart LR
    accTitle: Sensor Acceleration Boundary
    accDescr: The committed state and a dynamics-owned acceleration context enter the sensor model, which emits an IMU measurement for the estimator; the estimator never receives truth or dynamics inputs.

    simulation_clock[SimulationClock time]
    truth_state[Committed QuadState]
    dynamics_authority[Existing dynamics authority]
    acceleration_context[World acceleration context]
    sensor_model[Sensor model]
    imu_measurement[ImuMeasurement]
    estimator_provider[Estimator and provider]
    controller_observation[ControllerObservation]

    simulation_clock --> sensor_model
    truth_state --> dynamics_authority
    truth_state --> sensor_model
    dynamics_authority --> acceleration_context --> sensor_model
    sensor_model --> imu_measurement --> estimator_provider --> controller_observation

    classDef source fill:#f3f4f6,stroke:#6b7280,stroke-width:2px,color:#1f2937
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef output fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764

    class simulation_clock,truth_state source
    class dynamics_authority,acceleration_context,sensor_model process
    class imu_measurement,estimator_provider,controller_observation output
```

The truth-to-sensor edge is a permitted simulation boundary. The truth state and
acceleration context stop at the sensor model. After measurement creation:

```text
ImuMeasurement -> estimator/provider -> ControllerObservation
```

No estimator or observation adapter may request the plant-truth `QuadState`, a plant
`Wrench`, rotor state, or a dynamics derivative. The observation contract may use
`QuadState` as a structural carrier: the estimator may output estimated fields in
that carrier, and the adapter may inspect its observation fields and validity.
Those permissions do not grant access to plant truth or dynamics inputs.

## ⚙️ 4. Source and ownership rules

### Sensor model

The sensor model may receive:

- the committed `QuadState` at the sample boundary
- the world-frame acceleration context for that same committed state and time
- the explicit simulation timestamp
- injected sensor parameters and its own RNG/bias state

It returns only `ImuMeasurement`. It does not return an observation, initialize an
estimator, call a controller, or advance the simulation clock.

### Dynamics authority

The acceleration context must come from the existing dynamics/plant authority by a
side-effect-free evaluation at the committed state. It must not be reconstructed inside
`simulation.sensors` or `estimation`.

The handoff may use the linear-acceleration component of an existing state derivative,
provided that:

- the evaluation uses the committed state, not an RK4 stage state
- the held plant input for the relevant interval is explicit
- no rotor state, clock, log, or controller state advances
- no second rigid-body equation is introduced

### Estimator/provider

The estimator/provider consumes only the measurement contract. It may retain private
estimator state, but it cannot access the acceleration context separately. It does not
own the sensor bias, sensor RNG, plant state, or simulation time.

## ⏰ 5. Timestamp and scheduling semantics

At a sensor event at `t_k`, the measurement timestamp must be exactly the scheduler's
simulation timestamp:

```text
SimulationClock.time_s
    = SensorModel.sample(time_s)
    = ImuMeasurement.time_s
    = ControllerObservation.timestamp
```

The sensor sees the committed `x_k`. It must not see an RK4 intermediate state or the
future committed `x_(k+1)`. The acceleration context must correspond to `x_k` and the
held input that defines the plant behavior at that boundary; a newly computed future
controller command must not leak into the measurement at the same timestamp.

The scheduler remains the only owner of sample timing. Sensor bias advancement, if
enabled, occurs once at its explicit sensor-state boundary and never inside an RK4
derivative callback.

## 🧩 6. Context transport for future implementation

The future implementation needs a runner-owned immutable context with at least these values:

| Field | Required meaning | Owner |
| --- | --- | --- |
| `state` | Read-only committed `QuadState` at `t_k` | Scheduler |
| `acceleration_world_mps2` | Read-only World ENU acceleration at `t_k` | Dynamics/plant boundary |
| `time_s` | Exact `SimulationClock` timestamp | Scheduler |
| `sample_step_index` | Integer physics step index of this sensor event | Scheduler |
| `previous_held_plant_input` | Input held over `[t_(k-1), t_k)`, or the explicit initial input at `t_0` | Plant/scheduler boundary |

The context is frozen as the transport design by D-069. This historical Phase 6-6-5
document did not add a production type; the implementation still needs to choose a
concrete internal name and representation without growing positional callback arguments.

At `t_0`, D-069 first purely constructs the initial `PlantInput` from the explicit
initial rotor/actuator state, then purely evaluates dynamics at `x_0, t_0` using
that input. Neither operation integrates, advances actuator state, produces a
controller output, or creates a hidden physics step. The input may not be inferred
from the first controller update, an RK4 stage, or a zero-acceleration assumption.

## 🚫 7. Prohibited shortcuts

The following are outside this contract:

- adding a second acceleration or rigid-body model to `simulation.sensors`
- integrating acceleration inside the sensor model
- letting the estimator calculate acceleration from truth or rotor state
- passing `QuadState` through `ImuMeasurement`
- using an RK4 stage derivative as a sensor sample
- letting the sensor or estimator advance `SimulationClock`
- treating omitted acceleration as a general dynamic-simulation default
- changing `ImuMeasurement` semantics to carry truth state

The existing zero-acceleration default remains a narrow sensor-model convenience for
documented hover or gyro-only cases. It is not sufficient evidence for dynamic IMU
feedback integration.

## 🔍 8. Implementation gate and test plan

The earlier open choices now have these D-069 resolutions; implementation remains
subject to human review:

1. Transport a coherent immutable simulation/sensor context containing committed
   state, previous held input, simulation time, and world acceleration.
2. Evaluate `t_0` acceleration from explicit initial rotor/actuator state before
   controller output exists.
3. Do not proliferate scheduler callback parameters; choose a context boundary.
4. Reject unavailable, non-finite, or inconsistent context before sensor sampling.
5. Apply D-069's fail-fast initialization, freshness, and source policy before
   controller and plant updates.

Future tests should prove:

- sensor receives committed state and never an RK4 stage state
- acceleration context and measurement timestamp share the same simulation time
- specific-force frame and gravity signs remain unchanged
- dynamics evaluation used for sensing is side-effect-free
- sensor bias advances once per sensor boundary
- estimator receives only `ImuMeasurement`
- repeated runs with the same seed and context reproduce measurements exactly
- no sensor or estimator path imports controller code or owns simulation time

This document does not modify `simulation/sensors`, `simulation/scheduler`,
`simulation/runner`, `core/dynamics`, or `estimation`.
