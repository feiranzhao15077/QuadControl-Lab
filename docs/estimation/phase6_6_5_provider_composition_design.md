# Phase 6-6-5-d provider composition design

_Design freeze preparation for the observation-provider composition boundary — 2026-09-20_

---

## 📋 Scope and status

This document freezes the composition boundary for a future sensor-driven observation
path. It is a design and test-planning artifact only. It does not authorize a provider
factory, runner adapter, simulation bridge, controller connection, or estimator change.

| Status | Item |
| --- | --- |
| **Done** | `ControllerObservation`, field validity, source provenance, and `ObservationAdapter` |
| **Done** | Explicit provider lifecycle: `create → initialize → update → reset` |
| **Done** | `MinimalAttitudeEstimator` and standalone `ImuMeasurement → ControllerObservation` validation |
| **Design** | Composition-root ownership and mutually exclusive observation paths |
| **Current** | The formal V1 runner uses the explicit `IDEAL_BENCHMARK` path only |
| **Not done** | Formal runner integration of `ESTIMATED` observations |

The design inherits D-064, D-066, and D-067. In particular:

- `ControllerPipeline.step(state: QuadState, ...)` remains unchanged
- `ControllerObservation.state` is a structural carrier, not an assertion of plant truth
- `IDEAL_BENCHMARK` is benchmark-only and must remain explicitly traceable
- invalid or partial observations never trigger an automatic truth fallback
- the current `ObservationAdapter` does not fill missing fields or call a controller

## 🎯 Composition-root responsibilities

The composition root creates the concrete object graph for one run and selects one
observation path before execution starts. It injects the objects into the future runner
assembly; it does not move algorithmic ownership into the runner.

| Object | Created by | Owns state | Composition constraint |
| --- | --- | --- | --- |
| `SensorModel` | Composition root | Sensor RNG, bias, and sensor history | The sensor samples committed truth; it is not created by an estimator |
| `Estimator` | Composition root | Quaternion, estimated bias, history, initialization | The estimator consumes measurements only; it does not create a sensor |
| `ObservationProvider` | Composition root | Provider lifecycle and observation provenance | A provider must not construct or discover its estimator implicitly |
| `ObservationAdapter` | Composition root | No algorithmic state | The adapter is source-neutral and does not read truth or rewrite metadata |
| Scheduler/runner | Composition root | Scheduling references and run orchestration | It invokes injected components but owns no sensor or estimation algorithm |

For the current minimal implementation, `MinimalAttitudeEstimator` already emits a
`ControllerObservation` and therefore covers the estimator/provider role for standalone
validation. This does not authorize adding a wrapper or factory. A future separate
provider facade must be reviewed against the same lifecycle contract.

The lifecycle is explicit and layered:

```mermaid
flowchart LR
    accTitle: Observation component lifecycle
    accDescr: The composition root creates and injects the components, initialization is explicit, updates consume measurements, and reset returns stateful components to the uninitialized boundary.

    create[Create and inject components] --> initialize[Explicit initialize]
    initialize --> update[Process accepted measurements]
    update --> update
    update --> reset[Explicit reset]
    reset --> uninitialized[Return to UNINITIALIZED]

    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef boundary fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef terminal fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764

    class create,update process
    class initialize,reset boundary
    class uninitialized terminal
```

`reset()` clears the state owned by the component being reset. It must not reset the
`SimulationClock`, plant truth, controller state, or another component implicitly.

## 🔗 Mutually exclusive observation paths

Exactly one path is selected during assembly. The selection is immutable for the run;
there is no runtime source switch and no fallback edge between paths.

```mermaid
flowchart LR
    accTitle: Mutually exclusive observation paths
    accDescr: A run selects either the explicit truth benchmark path or the sensor and estimator path; both preserve provenance through the adapter, while invalid estimated output is blocked rather than replaced.

    select_path{Select path at assembly}
    truth_state[Committed true QuadState]

    subgraph benchmark_path ["Benchmark path"]
        benchmark_provider[IDEAL_BENCHMARK provider]
        benchmark_observation[Complete observation]
        benchmark_provider --> benchmark_observation
    end

    subgraph estimated_path ["Estimated path"]
        sensor_model[Sensor model]
        measurement[ImuMeasurement]
        estimator[Estimator]
        estimated_provider[ESTIMATED provider]
        estimated_observation[Estimated observation]
        sensor_model --> measurement --> estimator --> estimated_provider --> estimated_observation
    end

    select_path -->|IDEAL_BENCHMARK| benchmark_provider
    select_path -->|ESTIMATED| sensor_model
    truth_state --> benchmark_provider
    truth_state --> sensor_model
    benchmark_observation --> observation_adapter[ObservationAdapter]
    estimated_observation --> observation_adapter
    observation_adapter --> validity_gate{Required fields valid?}
    validity_gate -->|Yes| controller_pipeline[ControllerPipeline]
    validity_gate -->|No| unavailable[Explicit unavailable outcome]

    classDef truth fill:#f3f4f6,stroke:#6b7280,stroke-width:2px,color:#1f2937
    classDef benchmark fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef estimated fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef boundary fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12

    class truth_state truth
    class benchmark_provider,benchmark_observation benchmark
    class sensor_model,measurement,estimator,estimated_provider,estimated_observation estimated
    class select_path,observation_adapter,validity_gate,unavailable boundary
```

The truth input is allowed at two distinct simulation boundaries:

- The benchmark provider may read the committed truth explicitly to create an
  `IDEAL_BENCHMARK` observation.
- The simulated sensor may sample committed truth to create a measurement.

After measurement creation, the estimator/provider and adapter must not receive or query
truth. The second path therefore remains:

```text
Truth State
    → Sensor
    → Measurement
    → Estimator / Provider
    → ControllerObservation(source=ESTIMATED)
    → ObservationAdapter
```

The first path remains:

```text
Truth State
    → IDEAL_BENCHMARK Provider
    → ControllerObservation(source=IDEAL_BENCHMARK)
    → ObservationAdapter
```

`ESTIMATED` failure, invalidity, staleness, or uninitialized state produces an explicit
unavailable outcome under the current contract. It never activates the benchmark path.

## 🏷️ Provider provenance

Every observation and its associated artifact record must preserve the following
provenance fields without rewriting the source:

| Field | Meaning | Owner |
| --- | --- | --- |
| `source` | `IDEAL_BENCHMARK`, `ESTIMATED`, or `TEST_FAKE` | Producing provider |
| `provider_type` | Concrete provider/estimator type used for the run | Composition root metadata |
| `status` | Provider lifecycle state at the event boundary | Provider |
| `timestamp` | Measurement-derived simulation time | Measurement/provider chain |
| `field_validity` | Validity of position, velocity, attitude, and angular velocity | Observation provider |

`provider_type` is run metadata and does not expand `ControllerObservation`. `source` is
not a controller behavior switch: controllers must not branch on whether an observation
is ideal or estimated. Provenance is for audit, logging, debugging, and experiment
classification.

The timestamp chain is:

```text
SimulationClock
    → scheduled sensor time
    → ImuMeasurement.timestamp
    → ControllerObservation.timestamp
```

The provider must preserve the measurement timestamp. It must not use a wall clock, steal
the scheduler clock, or generate a second time state. Observation age and stale decisions
remain a scheduler/control-boundary concern.

## 🔒 Partial-observation boundary

The current `MinimalAttitudeEstimator` provides only the fields it actually estimates:

| State field | Current validity | Interpretation |
| --- | --- | --- |
| Position | `INVALID` | No position estimate exists |
| Velocity | `INVALID` | No velocity estimate exists |
| Attitude | `VALID` | Quaternion attitude estimate exists |
| Angular velocity | `VALID` | Body-rate estimate exists |
| Aggregate `validity` | `False` | The observation is not a complete `QuadState` estimate |

The `QuadState` inside this observation is a structural carrier. Invalid carrier values
are not estimates, must not be zero-filled or copied from truth, and must not be exposed as
complete controller input.

Consequently, the current `ObservationAdapter` blocks this partial observation from the
current `ControllerPipeline`. It cannot enter `PositionController` or the existing
controller pipeline through an implicit exception. Future control of an attitude-only
consumer requires either:

1. a complete estimator that makes all required fields valid; or
2. a separate ADR defining an attitude-only controller boundary and its required fields.

This phase does not approve either route.

## 🔄 Reset and failure semantics

| Event | Required outcome | Forbidden outcome |
| --- | --- | --- |
| Component creation | Component starts in its documented uninitialized state | Implicit initialization from truth or a hidden default source |
| Explicit `initialize` | Provider may become `READY` only after accepted initialization | Treating the first update as an undisclosed initialize operation |
| Provider `update` | Preserve measurement timestamp, source, and field validity | Rewriting source or filling missing state fields |
| Estimator `reset` | Clear estimator-owned state and return to `UNINITIALIZED` | Resetting clock, plant, controller, or sensor implicitly |
| Provider `reset` | Clear provider-owned lifecycle state and return to `UNINITIALIZED` | Returning `READY` without explicit reinitialization |
| Invalid observation | Return or record the invalid result for the upper boundary | Fallback to `IDEAL_BENCHMARK`, truth, or the previous estimate |
| Provider failure | Produce an explicit unavailable outcome | Silent source switching or hidden recovery policy |

The upper boundary may later choose whether to skip a control update, hold a command, or
terminate a run. That action is not selected by this composition design. Full replay uses
freshly constructed stateful components with the recorded seed; `reset()` is not an RNG
rewind or a substitute for reconstructing a run.

## 🧪 Test-plan design

No test file is created in this design-only phase. The future composition test suite should
be added as `tests/regression/test_provider_composition.py` after the interface gaps are
reviewed.

| Test area | Required evidence |
| --- | --- |
| Provider creation relation | Composition root injects sensor, provider/estimator, and adapter; no child creates another component |
| Lifecycle | `create → initialize → update → reset` is explicit and reset returns to `UNINITIALIZED` |
| Provenance | `source`, provider type, status, timestamp, and field validity remain traceable |
| No fallback | Invalid, stale, failed, or uninitialized estimated output never invokes the benchmark path |
| Truth isolation | Only the benchmark provider or sensor boundary receives truth; estimator/provider and adapter do not |
| Path exclusion | Exactly one provider path is active for a run and cannot switch at runtime |
| Partial validity | Minimal attitude output remains blocked before the current controller boundary |
| Deterministic replay | Same seed, initial state, schedule, and measurement sequence reproduce observations exactly |
| Timestamp authority | Observation timestamp equals the measurement timestamp and no wall-clock call occurs |
| Reset behavior | Reset clears the owning component only and requires explicit reinitialization |

The planned tests are structural contract tests. They must not run a controller closed
loop, introduce a provider factory, or use a new sensor model. AST/dependency checks should
continue to enforce:

```text
estimation   -X-> simulation
estimation   -X-> controllers
adapter      -X-> truth source
controller   -X-> simulation
```

## 🚫 Scope gate

This phase deliberately does not create or modify:

- a provider factory
- a runner adapter or simulation bridge
- `simulation/runner` or `simulation/scheduler` integration
- an estimator algorithm, EKF, sensor fusion, or position/velocity estimator
- `ControllerPipeline` or any controller implementation
- an `ESTIMATED` closed-loop experiment
- an automatic invalid-observation or failure policy

The approved endpoint is a frozen assembly boundary and test plan. Formal estimated
observation integration remains a later reviewed phase.
