# Phase 6-6-5 Observation Integration Design

_Architecture proposal for integrating an `ESTIMATED` observation path into the formal simulation runner without enabling estimator-based closed-loop control — 2026-09-20_

---

## 📋 1. Scope and status

This document audits the existing observation interfaces and proposes the future assembly
boundary for a sensor-driven observation path. It does not authorize production code,
replace the current benchmark path, or connect an estimator to a controller.

| Status | Item |
| --- | --- |
| **Done** | `ControllerObservation`, field validity, source provenance, and `ObservationAdapter` contracts |
| **Done** | `MinimalAttitudeEstimator` and standalone measurement-to-adapter validation |
| **Current** | `IDEAL_BENCHMARK` is the only observation source accepted by `V1ClosedLoopRunner` |
| **Design** | Formal runner boundary for sensor, estimator/provider, adapter, and provenance |
| **Not done** | Estimator-based controller integration |
| **Not done** | Full position and velocity estimation |
| **Not done** | Flight closed-loop validation with `ESTIMATED` observations |

This proposal inherits [D-064](../architecture/D-064-final-proposal.md),
[D-066](../architecture/D-066-proposal.md), and
[D-067](../architecture/D-067-proposal.md). In particular:

- `ControllerPipeline.step(state: QuadState, ...)` remains unchanged
- `IDEAL_BENCHMARK` remains an explicit benchmark-only truth path
- an `ESTIMATED` provider may not read plant truth
- `ObservationAdapter` remains source-neutral and does not fill invalid fields
- no failure, invalidity, or initialization state may trigger a truth fallback

## 🔍 2. Current interface audit

### Observation and measurement contracts

The current shared contracts already separate measurement, observation, and controller
input:

| Contract | Current responsibility | Relevant constraint |
| --- | --- | --- |
| `ImuMeasurement` | Immutable gyro, specific-force, and simulation timestamp sample | Contains no `QuadState` and reads no clock |
| `ObservationProviderProtocol` | Measurement-to-observation boundary | Returns `ControllerObservation | None` and owns lifecycle status |
| `ControllerObservation` | State carrier plus timestamp, aggregate validity, field validity, and source | State carrier is not plant truth by definition |
| `ObservationAdapter` | Validate a complete observation for the frozen controller state input | Partial observations produce `controller_state=None` |
| `ControllerPipeline` | Consume a `QuadState` for attitude and rate control | Its public API remains frozen |

`ObservationProviderStatus` currently contains `UNINITIALIZED`, `READY`, `STALE`,
`INVALID`, and `RESET`. The minimal estimator uses only `UNINITIALIZED` and `READY`; the
remaining statuses are contract vocabulary, not behavior already implemented by the
estimator.

### Concrete estimator behavior

`MinimalAttitudeEstimator` consumes only `ImuMeasurement` fields and emits
`ControllerObservation(source=ESTIMATED)`. It marks:

| State field | Validity |
| --- | --- |
| Position | `INVALID` |
| Velocity | `INVALID` |
| Attitude | `VALID` |
| Angular velocity | `VALID` |

Its aggregate `validity` is therefore `False`. The observation's `QuadState` is only a
structural carrier; the adapter correctly prevents that partial carrier from crossing the
current controller boundary.

### Formal runner behavior

`V1ClosedLoopRunner` currently requires every observation to have:

- `source == IDEAL_BENCHMARK`
- aggregate `validity == True`
- `timestamp == SimulationStep.time_s`
- a non-`None` controller state after adaptation

The current experiment composition creates the benchmark observation directly from the
committed true `QuadState`. No `IdealImu`, estimator, or measurement-driven provider is
part of that path.

## 🎯 3. Ownership and assembly design

### Construction ownership

The run composition root should create the concrete objects once per run and inject them
into the runner assembly. The composition root may be an experiment entry point or a
future reviewed runner factory; it must remain outside the sensor and estimator
algorithms.

| Object | Created by | State owner | Runner responsibility |
| --- | --- | --- | --- |
| Sensor model | Run composition root | Sensor owns RNG and physical sensor bias | Invoke only on sensor boundaries |
| Estimator | Run composition root | Estimator owns quaternion, estimated bias, history, and initialization state | Never inspect or mutate estimator internals |
| Observation provider role | Run composition root | Provider owns lifecycle orchestration; estimator retains algorithm state | Invoke with measurements and validate output provenance |
| Observation adapter | Run composition root | Stateless | Adapt without source-specific branches |

For the current minimal implementation, `MinimalAttitudeEstimator` already produces a
`ControllerObservation` and can satisfy most of the provider role. A separate provider
object is not justified merely to rename the estimator. However, the lifecycle mismatch
described in Section 8 must be resolved before the formal runner can depend only on
`ObservationProviderProtocol`.

### Runtime ownership

The runner may hold references to the injected sensor, provider, and adapter for the
duration of one run. Holding a reference does not transfer algorithm ownership:

- the sensor alone advances and resets sensor-owned state
- the estimator/provider alone advances and resets estimate-owned state
- the scheduler alone owns event timing and `SimulationClock` advancement
- the runner only connects event callbacks, enforces the selected path, and records logs

Full deterministic replay should reconstruct a fresh sensor with the same seed and a
fresh estimator/provider. Calling `reset()` mid-run is a distinct lifecycle event and
must not be treated as RNG rewind or full-run replay.

## 🔗 4. Mutually exclusive observation paths

Exactly one observation path must be selected when the run is assembled. Both paths may
exist in the codebase, but they must not be active in the same run and must not be chained
as fallbacks.

```mermaid
flowchart LR
    accTitle: Mutually Exclusive Observation Paths
    accDescr: A run selects either the explicit truth benchmark path or the sensor and estimator path; both preserve provenance through the adapter and no path falls back to the other.

    select_path{Select one run path}
    truth_state[Committed true QuadState]

    subgraph benchmark_path ["Benchmark path"]
        benchmark_provider[IDEAL_BENCHMARK provider]
        benchmark_observation[Complete ControllerObservation]
        benchmark_provider --> benchmark_observation
    end

    subgraph estimated_path ["Estimated path"]
        sensor_model[Sensor model]
        measurement[ImuMeasurement]
        estimator_provider[Estimator and provider]
        estimated_observation[Partial ControllerObservation]
        sensor_model --> measurement --> estimator_provider --> estimated_observation
    end

    select_path -->|IDEAL_BENCHMARK| benchmark_provider
    select_path -->|ESTIMATED| sensor_model
    truth_state --> benchmark_provider
    truth_state --> sensor_model
    benchmark_observation --> observation_adapter[ObservationAdapter]
    estimated_observation --> observation_adapter
    observation_adapter --> validity_gate{Required fields valid?}
    validity_gate -->|Yes| controller_pipeline[ControllerPipeline]
    validity_gate -->|No| blocked_output[No controller state]

    classDef truth fill:#f3f4f6,stroke:#6b7280,stroke-width:2px,color:#1f2937
    classDef benchmark fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef estimated fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef blocked fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12

    class truth_state truth
    class benchmark_provider,benchmark_observation benchmark
    class sensor_model,measurement,estimator_provider,estimated_observation estimated
    class select_path,validity_gate,blocked_output blocked
```

The truth edge into the sensor model is permitted because a simulated sensor must sample
the simulated vehicle. The boundary is strict after measurement creation: neither the
estimator/provider nor the adapter receives the truth state.

The two paths have these frozen meanings:

| Path | Truth access | Observation source | Intended use |
| --- | --- | --- | --- |
| Benchmark | Explicit provider access | `IDEAL_BENCHMARK` | Reproducible upper-bound benchmark |
| Estimated | Sensor model only | `ESTIMATED` | Future sensor-based observation evaluation |

`IdealImu` does not create an `IDEAL_BENCHMARK` observation. It is a sensor model that
creates an `ImuMeasurement`; an observation produced from that measurement remains
`ESTIMATED`.

## ⏰ 5. Time and lifecycle responsibilities

### Timestamp chain

The authoritative timestamp chain is:

```text
SimulationClock
    -> SimulationStep.time_s
    -> SensorModel.sample(time_s=...)
    -> ImuMeasurement.time_s
    -> Estimator/provider
    -> ControllerObservation.timestamp
```

Each arrow must preserve the numeric timestamp. The estimator may validate an explicitly
supplied compatibility argument against `measurement.time_s`, but it may not substitute
another time source. Wall clocks and hidden reads of `SimulationClock` remain prohibited.

The scheduler remains responsible for:

- sensor sample timing
- provider update timing
- control timing
- holding the latest committed observation between sensor events
- computing observation age at a control boundary

Staleness is evaluated as
`current_simulation_time - observation.timestamp`. Neither age nor a stale threshold is
stored in `ControllerObservation`. A provider may report algorithmic invalidity, but it
cannot independently determine control-boundary staleness without the current scheduler
time.

### Reset semantics

Reset remains explicit and layered:

| Reset action | Allowed effect | Forbidden effect |
| --- | --- | --- |
| `provider.reset()` | Clear estimator state and return to `UNINITIALIZED` | Reset clock, sensor RNG, controller, or plant |
| `sensor.reset()` | Apply the sensor model's documented state reset | Rewind RNG or reset estimator implicitly |
| Full run replay | Reconstruct all stateful components with the recorded seed | Reuse a previously advanced component graph |

After provider reset, no observation may be emitted as `READY` until explicit
initialization succeeds. Missing, invalid, or stale estimated output must not activate the
benchmark provider.

## 🔒 6. Partial-state control gate

The current adapter exposes a controller state only when every field is valid. Therefore
the current `MinimalAttitudeEstimator` cannot be connected to `ControllerPipeline`, even
though that pipeline currently reads only attitude and angular velocity.

Two future routes are architecturally possible:

| Route | Requirement | Consequence |
| --- | --- | --- |
| Wait for full estimator | Position, velocity, attitude, and angular velocity all valid | Existing adapter and controller boundary remain unchanged |
| Approve attitude-only control boundary | Explicitly declare required fields as attitude and angular velocity | Requires a separate ADR and a dedicated validity gate; position control remains prohibited |

An attitude-only route, if later approved, must satisfy all of the following:

- the selected consumer is limited to the existing attitude/rate inner-loop behavior
- position and velocity remain `INVALID` and are never silently filled
- a reviewed boundary checks required fields before calling the controller
- no position or altitude outer loop consumes the partial carrier
- source, timestamp, aggregate validity, and field validity remain logged
- a partial observation is never reclassified as a complete observation

This proposal does not approve that route. Until one route receives explicit approval,
`ESTIMATED` observations remain outside every controller closed loop.

## 📝 7. Provenance and failure behavior

`ControllerObservation.source` remains the authoritative per-observation provenance. The
runner must validate and preserve it, not assign or rewrite it.

Future estimated-path logs should record at least:

| Record | Source |
| --- | --- |
| Selected observation path | Run composition metadata |
| Provider implementation type | Run composition metadata |
| Sensor model type and seed | Run composition metadata |
| Measurement timestamp | `ImuMeasurement.time_s` |
| Observation timestamp and source | `ControllerObservation` |
| Aggregate and field validity | `ControllerObservation` |
| Provider/estimator status | Provider status at the event boundary |
| Stale decision | Scheduler/control boundary |

The following rule is mandatory:

```text
ESTIMATED unavailable, invalid, stale, or uninitialized
    -> explicit unavailable outcome
    -> no controller call under the current contract
    -> no IDEAL_BENCHMARK fallback
```

The response to an unavailable estimated observation—skip control, hold a previous
controller output, or terminate a run—is not selected here. That is a separate control
boundary policy and must be frozen before estimated closed-loop execution.

## ⚠️ 8. Interface gaps before implementation

### Provider initialization mismatch

`ObservationProviderProtocol` exposes `update()` and `reset()`, while
`EstimatorProtocol` and `MinimalAttitudeEstimator` require an explicit `initialize()`
before `update()`. A generic runner cannot correctly initialize the current estimator by
using only `ObservationProviderProtocol`.

The implementation phase must first choose one reviewed resolution:

1. extend the provider contract with explicit initialization
2. add a provider lifecycle boundary that calls the estimator's explicit
   `initialize()` and then `update()`
3. redefine provider `update()` initialization semantics and update the estimator
   contract consistently

The runner must not resolve this with reflection, `hasattr()`, exception-driven probing,
or a special case for `MinimalAttitudeEstimator`.

### Dynamic accelerometer truth context

The scheduler's sensor callback currently receives the committed state, while
`IdealImu.sample()` also needs `acceleration_world_mps2` for physically meaningful
specific force during dynamic motion. Omitting acceleration defaults it to zero, which is
valid only for the explicitly documented narrow case and is not a formal dynamic sensor
integration.

Before implementation, the simulation boundary must define how one committed sensor event
obtains:

- committed `QuadState` at `t_k`
- world-frame linear acceleration associated with `t_k`
- the exact held plant input used to derive that acceleration
- an initial acceleration/plant-input rule at `t_0`

This context may be assembled by the runner from a side-effect-free plant evaluation, but
it must not be taken from an RK4 stage, advance plant state, or create an additional time
source. Any scheduler callback signature change requires separate review because it
touches frozen Phase 6-5-b timing semantics.

### Stale-policy ownership

The status vocabulary includes `STALE`, but the provider protocol has no operation that
accepts current control time or marks staleness. The control boundary can compute age,
yet the ownership of the effective stale status and the unavailable-observation action is
not frozen. This must be resolved before a controller integration test can be meaningful.

## 🧪 9. Future test plan

The future integration stage should add
`tests/regression/test_estimated_runner_integration.py`. This stage does not create that
file or run a closed-loop experiment.

| Test area | Required evidence |
| --- | --- |
| Provider assembly | Concrete sensor, estimator/provider, and adapter are injected once per run |
| Mutual exclusion | Exactly one of benchmark or estimated paths is constructed and invoked |
| Source provenance | Every estimated observation and log entry remains `ESTIMATED` |
| No truth fallback | `None`, invalid, stale, or reset provider states never invoke the benchmark path |
| Truth isolation | Only the sensor model receives committed truth and acceleration context |
| Lifecycle | Initialization is explicit; reset returns the provider to `UNINITIALIZED` |
| Timestamp chain | Measurement and observation timestamps equal the scheduled sensor time |
| Partial validity | Current minimal estimator is blocked before `ControllerPipeline` |
| Deterministic replay | Same seed, initial state, schedule, and measurements reproduce bitwise outputs |
| Sensor timing | Sensor state advances once per sensor boundary, never inside RK4 stages |
| Provider timing | Estimator state advances once per accepted measurement, never at control-only events |
| Logging | Provider type, status, source, field validity, and timestamps are traceable |

Architecture tests should also scan dependencies to preserve:

```text
estimation  -X-> simulation
estimation  -X-> controllers
adapter     -X-> truth source
controller  -X-> simulation
```

## 🚫 10. Decision gate and non-goals

No production implementation should begin until the provider initialization mismatch,
dynamic sensor truth context, stale-policy ownership, and partial-state controller gate
have been reviewed.

This phase does not implement or authorize:

- an estimator adapter or provider wrapper
- runner or scheduler changes
- replacement of `IDEAL_BENCHMARK`
- estimator-based controller calls
- position or velocity estimation
- EKF, sensor fusion, GPS, magnetometer, or barometer support
- controller API changes
- noise, disturbance, or closed-loop experiments
- automatic source fallback

The approved endpoint of Phase 6-6-5-a remains unchanged: the `ESTIMATED` pipeline is
validated only through `ObservationAdapter`, while the formal closed loop continues to use
the explicit `IDEAL_BENCHMARK` path.
