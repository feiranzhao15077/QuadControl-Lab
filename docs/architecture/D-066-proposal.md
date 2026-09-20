# D-066 ObservationProvider Boundary

_Approved architecture decision for Phase 6-6-3; estimator implementation remains out of scope._

| Field | Value |
| --- | --- |
| **Status** | Approved |
| **Phase** | Phase 6-6-3 architecture boundary |
| **Nature** | Interface and ownership proposal only |
| **Implementation** | Observation and measurement contracts authorized; estimator not authorized |

---

## 📋 1. Context

D-064 froze the controller-facing observation contract, but it did not freeze the
runtime interface that converts sensor measurements into observations. The current V1
closed loop therefore remains an explicitly labelled truth-state benchmark:

```mermaid
flowchart LR
    accTitle: Current Benchmark Observation Path
    accDescr: The committed plant truth is wrapped as an explicitly labelled ideal benchmark observation before the existing controller consumes an equivalent QuadState.

    truth_state[Committed true QuadState] --> benchmark_observation[IDEAL_BENCHMARK observation]
    benchmark_observation --> controller_observation[ControllerObservation]
    controller_observation --> observation_adapter[ObservationAdapter]
    observation_adapter --> controller_pipeline[ControllerPipeline]

    classDef truth fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef controller fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class truth_state truth
    class benchmark_observation,controller_observation,observation_adapter contract
    class controller_pipeline controller
```

This path is useful for deterministic controller and plant benchmarks, but it is not
sensor feedback. A future sensor-based path requires a formal boundary between
`Measurement` and `ControllerObservation` without creating dependencies from
`controllers/**` to `simulation/**`.

The target architecture is:

```mermaid
flowchart LR
    accTitle: Future Measurement Observation Path
    accDescr: A sensor model produces a measurement, an estimator or provider produces an estimated controller observation, and the existing adapter supplies a QuadState-compatible view to the unchanged controller pipeline.

    truth_state[QuadState truth] --> sensor_model[Sensor model]
    sensor_model --> measurement[Measurement]
    measurement --> estimator_provider[Estimator or provider]
    estimator_provider --> estimated_observation[ControllerObservation ESTIMATED]
    estimated_observation --> observation_adapter[ObservationAdapter]
    observation_adapter --> controller_pipeline[ControllerPipeline]

    classDef truth fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764

    class truth_state truth
    class sensor_model,estimator_provider process
    class measurement,estimated_observation,observation_adapter contract
    class controller_pipeline process
```

The target flow imposes four mandatory separations:

- A sensor produces a measurement, not a `QuadState`
- An estimator or provider does not call a controller
- `ObservationAdapter` does not read plant truth
- `ControllerPipeline` does not know or branch on observation source

## 🔒 2. Inherited D-064 decisions

D-066 inherits and does not reopen the following approved D-064 decisions:

| Contract | Inherited decision |
| --- | --- |
| `ControllerObservation` | Immutable controller-facing complete-state observation |
| `state` | Uses the `QuadState` numerical structure without acquiring plant-truth semantics |
| `source` | Explicit provenance; used for logging, experiments, and assertions only |
| `validity` | Whole-observation usability |
| `timestamp` | Explicit simulation timestamp; stored age is prohibited |
| Adapter direction | `ControllerObservation` to a `QuadState`-compatible controller view |
| `IDEAL_BENCHMARK` | Explicit benchmark-only truth observation, never a production default |
| Time ownership | `SimulationClock` or explicitly supplied simulation time only |

In particular, D-066 must not change the existing controller boundary:

```python
ControllerPipeline.step(state: QuadState, ...)
```

Changing `ControllerPipeline` to consume `ControllerObservation` or another state type
would require a separate ADR.

## 🎯 3. Proposed ownership boundary

### ObservationProvider ownership

The proposed shared protocol belongs with the D-064 observation vocabulary in:

```text
core/contracts/observation.py
```

The shared contract may define types and protocol signatures only. It must not contain:

- estimator algorithms;
- sensor models;
- scheduler behavior;
- controller logic;
- plant truth access;
- configuration loading.

A future measurement-driven provider implementation belongs to a dedicated
`estimation/**` layer. That layer does not currently exist and is not created by this
proposal. `simulation/runner/**` may compose a sensor, provider, adapter, and controller,
but it does not own provider policy or estimator mathematics.

### Estimator ownership

A future estimator is one implementation of `ObservationProviderProtocol`. It owns its
private estimation state and transforms accepted measurement contracts into
`ControllerObservation(source=ESTIMATED)`.

An estimator must not:

- call `ControllerPipeline`;
- call the mixer or actuator policy;
- advance `SimulationClock`;
- integrate the plant;
- read `QuadState` truth;
- silently fall back to `IDEAL_BENCHMARK`.

### Composition ownership

The composition root may connect:

```text
sensor -> provider -> adapter -> controller
```

It may select an approved provider at run construction time. It must not silently switch
source during a run when a provider becomes unavailable.

## ⚙️ 4. ObservationProvider protocol candidate

The candidate protocol is intentionally narrower than an estimator API:

```python
class ObservationProviderProtocol(Protocol[MeasurementT]):
    @property
    def status(self) -> ObservationProviderStatus:
        ...

    def update(
        self,
        *,
        measurement: MeasurementT,
        time_s: float,
    ) -> ControllerObservation | None:
        ...

    def reset(self) -> None:
        ...
```

This is a proposed contract, not an implementation authorization.

### Update result

`update()` may return `None` when no complete `QuadState`-compatible observation can yet
be formed. This is required during initialization because D-064 does not permit fabricating
a zero or truth-derived state merely to satisfy a return type.

`update()` may return a `ControllerObservation(validity=False)` only when the provider has
a concrete state payload to report but declares that complete payload unusable. The
adapter must continue to expose `controller_state=None` for such an observation. Returning
an invalid observation does not decide whether control is skipped, held, or terminated.

### Initialization

The provider begins in `UNINITIALIZED`. Until sufficient initialization information has
been accepted:

- `status` remains `UNINITIALIZED`;
- `update()` returns `None` unless it detects a contract-level failure;
- no valid observation is committed;
- truth may not be read to accelerate initialization.

An unrecoverable invalid initialization input may transition the provider to `INVALID`.
The existing D-064 transition table then requires reset before recovery.

### Private state

A provider implementation may retain private algorithm state such as:

- estimated bias;
- covariance;
- bounded measurement history;
- initialization accumulators.

These values are not added to `ControllerObservation`. Estimated bias is distinct from the
sensor model's injected truth bias; a provider must not read or mutate the sensor's hidden
truth state.

### Truth prohibition

`ObservationProviderProtocol` implementations with source `ESTIMATED` must not receive or
read plant truth. A provider that deliberately receives truth is a separately declared
`IDEAL_BENCHMARK` provider and may be used only in explicit benchmark composition.

## 🔄 5. Lifecycle semantics

The proposal retains the D-064 lifecycle values and transition table.

```mermaid
stateDiagram-v2
    accTitle: Observation Provider Lifecycle
    accDescr: A provider initializes before becoming ready, can become stale or invalid, and reset always returns it through the reset state to uninitialized.

    [*] --> UNINITIALIZED: Construct provider
    UNINITIALIZED --> READY: Accept initialization
    UNINITIALIZED --> INVALID: Reject initialization
    READY --> STALE: Boundary marks stale
    READY --> INVALID: Detect invalid state
    STALE --> READY: Accept fresh update
    STALE --> INVALID: Detect invalid state
    UNINITIALIZED --> RESET: Request reset
    READY --> RESET: Request reset
    STALE --> RESET: Request reset
    INVALID --> RESET: Request reset
    RESET --> UNINITIALIZED: Reset completes
```

### Stale ownership

The scheduler/control boundary owns:

- the current simulation time;
- the stale threshold;
- observation-age calculation;
- the decision that a committed observation is stale.

The provider does not read a clock and does not own the threshold. If a runtime API later
needs to reflect `STALE` through `provider.status`, the scheduler/control boundary must do
so through an explicit lifecycle notification at a discrete scheduling boundary. The
exact notification method remains an implementation-detail decision; autonomous provider
clock reads are prohibited.

### Invalid semantics

`INVALID` means the provider cannot currently produce a complete usable observation.
Neither the provider nor adapter may respond by:

- substituting truth;
- constructing a zero state;
- silently reusing a previous state;
- calling the controller;
- terminating the simulation.

The response to invalid data remains a later control-boundary policy decision.

### Reset semantics

During reset, status is `RESET`. After synchronous `reset()` completion, status is
`UNINITIALIZED`, never `READY`. Reset clears provider-owned initialization and estimator
state but does not:

- rewind or advance `SimulationClock`;
- modify plant truth;
- modify controller state;
- sample a sensor;
- manufacture a valid observation.

### Source lifecycle

The output source is fixed by provider type and run composition:

| Provider category | Required source |
| --- | --- |
| Measurement-driven estimator/provider | `ESTIMATED` |
| Explicit truth benchmark provider | `IDEAL_BENCHMARK` |
| Unit or regression test double | `TEST_FAKE` |

Source is immutable for each committed observation. Provider failure, reset, or stale data
must not cause an automatic source transition. In particular, an unavailable estimator
must never fall back to `IDEAL_BENCHMARK`.

## 📦 6. Measurement contract placement

### Option A: Keep `simulation.sensors.ImuMeasurement`

The existing `ImuMeasurement` remains owned by `simulation/sensors`.

Advantages:

- no immediate file migration;
- current sensor implementation remains simple.

Disadvantages:

- a future top-level estimator must depend on `simulation`;
- measurement vocabulary remains coupled to one execution layer;
- reuse outside the formal simulator becomes awkward.

### Option B: Promote to `core/contracts/measurement.py`

The immutable measurement data contract moves to the existing shared contract layer.
Sensor implementations and estimators both depend on that contract.

Advantages:

- preserves downward dependency direction;
- separates measurement vocabulary from sensor implementation;
- matches D-064 ownership of shared observation vocabulary;
- avoids a new top-level package.

Disadvantages:

- expands the scope of `core/contracts`;
- requires a deliberate compatibility migration from the existing import path;
- must not move sensor behavior into `core`.

### Option C: Add `contracts/measurement/`

A new top-level contract package owns measurements independently of `core`.

Advantages:

- makes shared vocabulary explicit;
- avoids describing all contracts as core physics.

Disadvantages:

- introduces a new repository layer and import root;
- duplicates the role already approved for `core/contracts`;
- increases migration and architecture-governance cost.

### Recommendation

This proposal recommends **Option B**: place immutable measurement data contracts in
`core/contracts/measurement.py`, while keeping sensor models in `simulation/sensors/**`
and future estimator implementations in `estimation/**`.

The intended dependency shape is:

```mermaid
flowchart TB
    accTitle: Shared Measurement Contract Dependencies
    accDescr: Sensor and estimator implementations depend on the shared measurement contract, while the controller depends only on observation and state contracts.

    measurement_contract[Measurement contract] --> sensor_model[Sensor implementation]
    measurement_contract --> estimator_provider[Estimator or provider]
    observation_contract[Observation contract] --> estimator_provider
    observation_contract --> observation_adapter[ObservationAdapter]
    state_contract[QuadState contract] --> observation_contract
    state_contract --> controller_pipeline[ControllerPipeline]
    observation_adapter --> controller_pipeline

    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef implementation fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class measurement_contract,observation_contract,state_contract contract
    class sensor_model,estimator_provider,observation_adapter,controller_pipeline implementation
```

Approval of D-066 would approve the ownership direction, not authorize moving
`ImuMeasurement`. The migration requires a separately reviewed implementation step with
compatibility tests.

## 🏷️ 7. ObservationSource decision

The existing source values remain unchanged:

```text
ESTIMATED
IDEAL_BENCHMARK
TEST_FAKE
```

`IDEAL_SENSOR` is not added. `IdealImu` is a sensor model that emits `ImuMeasurement`; it
is not an observation source and does not reconstruct `QuadState`.

A future synthetic-sensor benchmark requiring a distinct provenance category must be
proposed through another ADR. It must not overload `IDEAL_BENCHMARK` or `ESTIMATED`.

## 🔗 8. ObservationAdapter long-term responsibility

`ObservationAdapter` remains the common controller entry for every approved
`ControllerObservation` source. Its responsibilities remain limited to:

- validating the observation contract;
- refusing to expose invalid state;
- preserving timestamp, validity, and source metadata;
- exposing the existing `QuadState`-compatible controller input.

It must not:

- read truth;
- consume sensor measurements;
- estimate state;
- evaluate a stale threshold;
- select an observation source;
- invoke `ControllerPipeline`;
- hold the previous state as a fallback.

The controller continues to receive `QuadState` and remains unaware of observation
source. Any future source-specific controller behavior would violate D-064 and require a
new architecture decision.

## 🧪 9. Required contract tests

Approval of this ADR would require an implementation plan covering, at minimum:

| Test area | Required evidence |
| --- | --- |
| Provider contract | Source, timestamp, and validity propagate without mutation |
| Initialization | No fabricated observation before a complete state exists |
| Invalid update | Invalid data never exposes a controller state |
| Lifecycle | Reset passes through `RESET` and completes at `UNINITIALIZED` |
| Staleness | Threshold and age remain outside the immutable observation |
| Truth isolation | An `ESTIMATED` provider has no truth input |
| Adapter purity | Adapter does not read truth, call controller, or change state |
| Controller compatibility | `ControllerPipeline.step(state: QuadState, ...)` remains unchanged |
| Benchmark regression | Existing `IDEAL_BENCHMARK` results retain explicit provenance |
| Import direction | `controllers/**` does not import `simulation/**` |

No estimator algorithm is required to satisfy these contract tests. A deterministic test
double may exercise the provider protocol with `source=TEST_FAKE`.

## ⚠️ 10. Consequences and risks

### Positive consequences

- Measurement and observation become distinct, reviewable boundaries
- Controllers remain independent of simulation and estimator implementation
- Benchmark truth feedback remains explicit and auditable
- A future estimator can be added without rewriting `ControllerPipeline`
- Provider state updates remain outside RK4 derivative stages

### Negative consequences

- A shared measurement contract migration is required before estimator implementation
- Multi-rate stale handling still needs a concrete scheduler integration design
- Invalid-observation control behavior remains deliberately unresolved

### Risks

| Risk | Impact | Mitigation |
| --- | --- | --- |
| Truth hidden behind estimator naming | Invalid sensor evidence | Forbid truth input for `ESTIMATED` providers |
| Silent source fallback | Provenance corruption | Fix source per provider and run composition |
| Fabricated initialization state | False valid controller input | Permit `update()` to return `None` |
| Provider-owned wall clock | Nondeterministic timing | Require explicit simulation time |
| Measurement contract migration breaks imports | Interface churn | Use a separately reviewed compatibility migration |

## 🚫 11. Explicit exclusions

D-066 does not authorize:

- EKF, UKF, complementary filter, or observer implementation;
- sensor fusion;
- GPS, magnetometer, barometer, delay, or dropout models;
- true sensor-feedback closed-loop wiring;
- controller API or `ControllerPipeline` changes;
- source-dependent controller logic;
- baseline, gain, physics, scheduler, or integrator changes;
- noise, Monte Carlo, or new closed-loop experiments.

## 📍 12. Open questions and approval gate

The following items require human approval before implementation:

| ID | Question | Proposal |
| --- | --- | --- |
| `P6-6-3-O-1` | Measurement contract location | Approve `core/contracts/measurement.py` |
| `P6-6-3-O-2` | Provider protocol ownership | Approve `core/contracts/observation.py` |
| `P6-6-3-O-3` | Estimator implementation ownership | Reserve future `estimation/**` |
| `P6-6-3-O-4` | Initialization return | Approve `ControllerObservation | None` |
| `P6-6-3-O-5` | Invalid observation return | Allow only with a concrete payload and `validity=False` |
| `P6-6-3-O-6` | Stale owner | Scheduler/control boundary owns age and threshold |
| `P6-6-3-O-7` | Reset completion state | Approve `RESET -> UNINITIALIZED` |
| `P6-6-3-O-8` | Provider private state | Allow estimator bias, covariance, and bounded history |
| `P6-6-3-O-9` | Invalid/stale controller action | Defer to a later policy ADR |

The approved contract implementation is limited to the observation/provider and measurement
boundaries. The following work remains deferred:

```text
D-066: Approved
Observation boundary contract: Implemented
Estimator implementation: Not authorized
Sensor-feedback closed loop: Not authorized
```
