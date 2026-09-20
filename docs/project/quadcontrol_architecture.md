# QuadControl Lab — Architecture

*Final architecture view for project review and résumé presentation; implementation boundaries remain the source of truth.*

---

## 🧭 Layered view

The project is presented as six logical layers. `core/contracts` is the shared vocabulary layer; the remaining layers own physics, orchestration, estimation, control, and evidence respectively.

```mermaid
flowchart TB
    accTitle: QuadControl Lab software layers
    accDescr: Six layers are ordered from shared contracts through physics, simulation, estimation, control, and experiments. Dependencies point toward lower-level contracts or injected services and do not form cycles.

    l5["L5 experiments\ncomposition + evidence"]
    l4["L4 controller\nattitude + rate loops"]
    l3["L3 estimation\nmeasurement to observation"]
    l2["L2 simulation\nclock + plant orchestration"]
    l1["L1 physics\ndynamics + motor + mixer"]
    l0["L0 core contracts\nstate + shared data contracts"]

    l5 --> l4
    l5 --> l3
    l5 --> l2
    l4 --> l0
    l3 --> l0
    l2 --> l1
    l2 --> l0
    l1 --> l0
```

The arrows describe permitted composition/dependency direction, not a claim that every module imports every lower layer. The practical rule is that lower layers never reach upward into experiments, controllers, or simulation orchestration.

## 🔗 Dependency boundaries

| Relationship | Status | Meaning |
| --- | --- | --- |
| `simulation → core` | Allowed | Simulation uses shared state, motor, dynamics, and contract APIs. |
| `simulation → estimation` | Forbidden | The formal simulation layer does not own or import estimator algorithms. |
| `estimation → core/contracts` | Allowed | Estimators consume measurement contracts and produce observation contracts. |
| `estimation → simulation` | Forbidden | Estimation receives measurements, not simulation internals or truth state. |
| `estimation → controllers` | Forbidden | Estimation stops at `ControllerObservation`. |
| `controllers → simulation` | Forbidden | Controller laws are independent of the simulation implementation. |
| `experiments → lower layers` | Allowed by explicit composition | Experiments assemble already-defined modules and record provenance. |

No layer may create a hidden second owner for dynamics, time, control gains, or observation provenance.

## 🔄 Observation and control data flow

```mermaid
flowchart LR
    accTitle: Observation paths and common control plant
    accDescr: A benchmark path wraps committed truth directly, while an estimated path converts truth through an IMU and attitude estimator. Both stop at an explicit observation adapter before the unchanged controller pipeline and common plant path.

    truth_state["Committed QuadState"]
    benchmark["IDEAL_BENCHMARK\nbenchmark provider"]
    sensor["IdealImu\nsensor model"]
    measurement["ImuMeasurement"]
    estimator["MinimalAttitudeEstimator"]
    estimated["ESTIMATED\npartial observation"]
    adapter["ConsumerObservationAdapter\nconsumer profile"]
    controller["ControllerPipeline\nunchanged API"]
    wrench["Wrench"]
    allocation["Mixer allocation"]
    actuator["ActuatorPolicy\nActuatorDecision"]
    rotor["RotorCommand → RotorState"]
    forces["core.motor.rotor_forces"]
    rigid_body["simulation.dynamics + core.dynamics"]
    rk4["RK4 + state commit"]

    truth_state --> benchmark --> adapter
    truth_state --> sensor --> measurement --> estimator --> estimated --> adapter
    adapter --> controller --> wrench --> allocation --> actuator --> rotor --> forces --> rigid_body --> rk4 --> truth_state
```

### Observation semantics

- `IDEAL_BENCHMARK` is an explicit truth-backed benchmark path. It is useful for separating controller/plant behavior from estimator error, but it is not deployable sensing architecture.
- `ESTIMATED` is produced from `ImuMeasurement` by the minimal attitude estimator. Its valid fields are attitude and body angular velocity; position and velocity remain invalid.
- `ConsumerObservationAdapter` checks the selected consumer requirement. It does not fill invalid fields, read truth, rewrite `source`, or convert partial validity into aggregate validity.
- The current controller call remains `ControllerPipeline.step(state: QuadState, ...)`; the accepted state view is consumer-scoped and carries provenance outside the controller API.

## 🧱 Ownership map

| Concern | Owner | Explicit non-owner |
| --- | --- | --- |
| Rigid-body equations | `core.dynamics` | `simulation.runner`, `experiments` |
| Rotor speed to force/torque | `core.motor` | `simulation.motors` |
| Wrench allocation | `core.mixer` | `controllers`, `runner` |
| Simulation time and integration | `simulation.clock`, `simulation.integrator` | sensors, estimators, controllers |
| Sensor measurement generation | `simulation.sensors` | estimators, controllers |
| Measurement-to-observation estimation | `estimation` | sensors, controllers, truth state |
| Consumer validity decision | `core.contracts` adapter | controller laws, provider fallback |
| Control law | `controllers` | simulation and experiments |
| Experiment provenance and artifacts | `experiments` / result directories | physics models |

## 🧪 Validation boundary

The architecture supports deterministic formal plant experiments and a separate estimated-observation assembly path. Validation results are indexed in [`validation_summary.md`](validation_summary.md).

The estimated attitude path has been validated through observation production and attitude/rate inner-loop assembly. It has not been promoted to a full-state estimated flight runner: that would require a separately approved timing/latency boundary and position/velocity estimation.

