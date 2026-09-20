# Phase 6-6-3 Observation Boundary Design

_Implementation-readiness plan for D-066; this document contains no runtime implementation._

| Field | Value |
| --- | --- |
| **Status** | Approved design; contract implementation completed |
| **Decision dependency** | D-064 Approved; D-066 Approved |
| **Code changes authorized** | Observation and measurement contracts only |
| **Experiment execution authorized** | None |

---

## 📋 1. Scope and current state

Phase 6-6-3 prepares the boundary required to migrate from explicit truth-state benchmark
feedback to a future measurement-driven estimate. It does not implement that migration.

The current closed loop is:

```mermaid
flowchart LR
    accTitle: Current Phase Six Observation Flow
    accDescr: The formal V1 runner uses committed truth only through an explicit ideal benchmark observation before adapting it to the frozen controller input.

    committed_truth[Committed true QuadState] --> ideal_benchmark[IDEAL_BENCHMARK]
    ideal_benchmark --> observation[ControllerObservation]
    observation --> adapter[ObservationAdapter]
    adapter --> controller[ControllerPipeline QuadState]

    classDef truth fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class committed_truth truth
    class ideal_benchmark,observation,adapter contract
    class controller process
```

The future target is:

```mermaid
flowchart LR
    accTitle: Planned Sensor Observation Flow
    accDescr: A sensor measurement crosses a shared measurement contract into a future estimator provider, which emits an estimated observation for the unchanged adapter and controller.

    truth_state[QuadState truth] --> sensor_model[Sensor model]
    sensor_model --> measurement[Measurement contract]
    measurement --> provider[Estimator provider]
    provider --> observation[ControllerObservation ESTIMATED]
    observation --> adapter[ObservationAdapter]
    adapter --> controller[ControllerPipeline QuadState]

    classDef truth fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class truth_state truth
    class measurement,observation,adapter contract
    class sensor_model,provider,controller process
```

`IDEAL_BENCHMARK` remains available only for explicitly labelled benchmark experiments.
It is not IMU feedback, estimator output, sensor fusion, or a deployable observation
architecture.

## 🔍 2. Existing interface audit

| Component | Current input | Current output | Current status |
| --- | --- | --- | --- |
| `IdealImu` | `QuadState`, explicit time, optional world acceleration | `ImuMeasurement` | Sensor model only |
| `ControllerObservation` | `QuadState`-compatible payload and metadata | Immutable observation | Implemented by D-064 |
| `ObservationProviderStatus` | Explicit lifecycle transition request | Lifecycle vocabulary | Implemented contract only |
| `ObservationAdapter` | `ControllerObservation` | `ObservationAdapterResult` | Stateless and source-agnostic |
| `ControllerPipeline` | `QuadState` | `ControlStep` | Frozen, unchanged |
| `ObservationProvider` | Measurement | Observation | Not implemented |
| Estimator | Measurement history | Estimated state | Not implemented |

The current contract gap is not a missing data copy. An IMU measurement does not contain
position, velocity, and attitude as a complete `QuadState`; state reconstruction requires
an estimator boundary and lifecycle.

## 🎯 3. Proposed interface freeze

Subject to D-066 approval, Phase 6-6-3 would freeze:

1. `ObservationProviderProtocol` as the measurement-to-observation boundary
2. `core/contracts/observation.py` as the protocol ownership location
3. `core/contracts/measurement.py` as the recommended shared measurement location
4. future `estimation/**` as estimator implementation ownership
5. scheduler/control boundary ownership of stale threshold and age calculation
6. `RESET -> UNINITIALIZED` as reset completion semantics
7. fixed observation source per provider and run composition
8. `ObservationAdapter` as the common, source-neutral controller adapter
9. the current `ControllerPipeline.step(state: QuadState, ...)` interface

The proposed protocol return is `ControllerObservation | None`. `None` represents “no
complete observation exists yet” and avoids fabricating a state during initialization.
An invalid observation is allowed only when a concrete payload exists and is explicitly
marked `validity=False`.

## 🔗 4. Dependency boundaries

### Allowed direction

```text
simulation.runner
    -> simulation.sensors
    -> future estimation provider
    -> core.contracts observation adapter
    -> controllers

simulation.sensors
    -> core.contracts measurement

future estimation
    -> core.contracts measurement
    -> core.contracts observation
    -> core.state

controllers
    -> core.state
```

### Prohibited direction

```text
controllers -> simulation
ObservationAdapter -> plant truth source
ObservationAdapter -> sensor model
future estimator -> ControllerPipeline
future estimator -> core.dynamics
future estimator -> SimulationClock advancement
ESTIMATED provider -> QuadState truth
```

The composition root may invoke components in order, but invocation does not transfer
algorithm ownership to the runner.

## 🧪 5. Test plan

The following tests implement the approved contract boundary. They do not implement an
estimator or sensor-feedback closed loop.

### `tests/unit/test_observation_provider_contract.py`

Required cases:

- provider protocol structural conformance;
- source preserved as `ESTIMATED` or `TEST_FAKE`;
- timestamp preserved exactly from explicit simulation time;
- whole-observation validity propagated unchanged;
- initialization returns no fabricated observation;
- invalid observation does not expose controller state;
- reset clears provider-owned state;
- reset completes at `UNINITIALIZED`, not `READY`;
- provider update does not advance a clock;
- provider input and returned observation are immutable;
- provider cannot silently switch to `IDEAL_BENCHMARK`.

### `tests/unit/test_observation_boundary.py`

Required cases:

- adapter does not read plant truth;
- adapter does not call `ControllerPipeline`;
- adapter does not mutate observation or state;
- adapter preserves source, timestamp, and validity;
- adapter exposes the exact valid `QuadState` payload;
- adapter exposes no state for invalid observation;
- adapter contains no source-specific control branch;
- stale-threshold calculation is absent from the adapter.

### `tests/regression/test_phase6_observation_boundary.py`

Required cases:

- existing `IDEAL_BENCHMARK` baseline numerical output is unchanged;
- every benchmark observation records `IDEAL_BENCHMARK` provenance;
- controller input remains a `QuadState`;
- no current baseline is relabelled as sensor or estimator feedback;
- `controllers/**` has no import from `simulation/**`;
- a deterministic fake provider can traverse provider, adapter, and controller boundaries
  without truth access;
- provider update occurs only at an explicit discrete boundary, never inside RK4 stages.

### Test evidence limits

Passing these tests would prove contract wiring and dependency boundaries only. It would
not prove estimator accuracy, observability, convergence, noise robustness, or flight
safety.

## 📦 6. Planned file changes after approval

The implementation stage should remain small and separately reviewed.

| Planned file | Purpose | Approval dependency |
| --- | --- | --- |
| `core/contracts/observation.py` | Add the narrow provider protocol | D-066 approval |
| `core/contracts/measurement.py` | Own immutable measurement contracts | `P6-6-3-O-1` approval |
| `core/contracts/__init__.py` | Export approved shared contracts | Contract implementation approval |
| `simulation/sensors/model.py` | Import or re-export the shared measurement type | Compatibility migration approval |
| `tests/unit/test_observation_provider_contract.py` | Freeze protocol and lifecycle | D-066 approval |
| `tests/unit/test_observation_boundary.py` | Freeze adapter purity | D-066 approval |
| `tests/regression/test_phase6_observation_boundary.py` | Protect benchmark and dependencies | D-066 approval |

No `estimation/**` implementation belongs in this first contract step.

## ⚠️ 7. Open questions

| ID | Open item | Required decision |
| --- | --- | --- |
| `P6-6-3-O-1` | Measurement contract location | Choose `core/contracts/measurement.py`, current simulation ownership, or a new root |
| `P6-6-3-O-2` | Provider protocol ownership | Confirm `core/contracts/observation.py` |
| `P6-6-3-O-3` | Estimator lifecycle owner | Confirm future `estimation/**` |
| `P6-6-3-O-4` | Initialization result | Confirm `None` until a complete observation exists |
| `P6-6-3-O-5` | Invalid result | Confirm invalid observation only with a concrete payload |
| `P6-6-3-O-6` | Stale status notification | Define explicit scheduler-to-boundary notification mechanism |
| `P6-6-3-O-7` | Invalid/stale controller action | Defer to a separate policy ADR |
| `P6-6-3-O-8` | Measurement migration compatibility | Decide re-export or immediate import migration |
| `P6-6-3-O-9` | Provider private history | Define whether a bound is required by contract or implementation |

## 🚫 8. Explicitly excluded work

This stage does not implement or authorize:

- EKF, UKF, complementary filter, or any estimator;
- sensor fusion;
- GPS, magnetometer, barometer, delay, or dropout;
- real sensor-feedback controller wiring;
- `ControllerPipeline` or controller API changes;
- `ObservationSource` expansion;
- source-dependent controller behavior;
- baseline, gain, configuration, physics, scheduler, or integrator changes;
- noise experiments, Monte Carlo, or new closed-loop experiments.

## 📍 9. Review and stop condition

The observation/provider and measurement contract implementation is complete. Estimator
ownership, sensor-feedback wiring, and the remaining deferred policy questions stay outside
this stage.

```text
D-066: Approved
Phase 6-6-3 contract implementation: Complete
Phase 6-6-4: Not entered
```
