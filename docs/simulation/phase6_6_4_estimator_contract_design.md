# Phase 6-6-4-a Estimator Contract Design

_Candidate contract for the Measurement to Estimator to Observation boundary; no estimator implementation is authorized._

| Field | Value |
| --- | --- |
| **Status** | Design Pending Review |
| **Inherited decisions** | D-064 and D-066 |
| **Code changes authorized** | None |
| **Estimator implementation** | Prohibited in this stage |

---

## 📋 1. Context and objective

D-066 established the generic measurement-to-observation boundary:

```text
Measurement
    -> ObservationProviderProtocol
    -> ControllerObservation | None
```

Phase 6-6-4-a narrows that generic boundary for a future estimator without selecting an
estimation algorithm. The target flow is:

```mermaid
flowchart LR
    accTitle: Estimator Contract Boundary
    accDescr: A shared measurement enters a future estimator, which emits an explicitly estimated controller observation before the unchanged adapter and controller pipeline.

    measurement[Measurement contract] --> estimator[EstimatorProtocol]
    estimator --> observation[ControllerObservation ESTIMATED]
    observation --> adapter[ObservationAdapter]
    adapter --> controller[ControllerPipeline QuadState]

    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class measurement,observation,adapter contract
    class estimator,controller process
```

This design freezes responsibilities, lifecycle semantics, timestamp rules, and dependency
direction only. It does not implement an EKF, complementary filter, observer, propagation
model, sensor fusion algorithm, or closed-loop sensor-feedback path.

## 🔒 2. Inherited boundaries

The following approved decisions remain unchanged:

| Boundary | Inherited rule |
| --- | --- |
| Measurement ownership | Immutable data contracts live in `core/contracts/measurement.py` |
| Observation ownership | `ControllerObservation` remains the controller-facing data contract |
| Provider boundary | `ObservationProviderProtocol` owns measurement-to-observation transformation |
| Observation source | Estimator output uses `ObservationSource.ESTIMATED` |
| Initialization gap | No complete observation may be represented as `None` |
| Invalid observation | A concrete payload may be marked `validity=False` |
| Stale ownership | Scheduler/control boundary derives age and applies the stale threshold |
| Controller compatibility | `ControllerPipeline.step(state: QuadState, ...)` remains unchanged |
| Adapter responsibility | Adapter validates and exposes state but does not estimate or read truth |
| Benchmark separation | `IDEAL_BENCHMARK` remains benchmark-only and is never an estimator fallback |

The estimator must not redefine any of these contracts.

## 🎯 3. Candidate EstimatorProtocol

### Recommended output

The recommended public output is:

```text
ControllerObservation | None
```

A separate public `EstimatedState` type is not recommended for this phase. D-064 already
provides the semantic separation from plant truth through `ControllerObservation`, while
its `state` field reuses the established `QuadState` numerical structure. Adding another
complete-state payload would duplicate position, velocity, attitude, and angular-rate
contracts without giving the controller a new capability.

Estimator-specific diagnostics such as covariance and estimated bias remain private or may
later be exposed through a separate diagnostic contract. They do not enter
`ControllerObservation`.

### Candidate signature

The estimator is a specialized observation provider:

```python
class EstimatorProtocol(
    ObservationProviderProtocol[MeasurementT],
    Protocol[MeasurementT],
):
    @property
    def status(self) -> ObservationProviderStatus:
        ...

    def initialize(
        self,
        measurement: MeasurementT,
        time_s: float,
    ) -> ControllerObservation | None:
        ...

    def update(
        self,
        measurement: MeasurementT,
        time_s: float,
    ) -> ControllerObservation | None:
        ...

    def reset(self) -> None:
        ...
```

The candidate remains generic over `MeasurementT`. The first implementation may consume
`ImuMeasurement`, but the protocol does not assume IMU-only estimation or introduce GPS,
magnetometer, or barometer contracts.

### Method ownership

| Method | Responsibility | Explicit exclusions |
| --- | --- | --- |
| `initialize` | Accumulate accepted measurements until a complete estimate exists | No truth read, controller call, or fabricated state |
| `update` | Advance estimator-owned state from an explicit measurement and time | No clock read, plant integration, or source fallback |
| `reset` | Clear estimator-owned state and return to pre-initialized lifecycle | No sensor reset, controller reset, or clock mutation |
| `status` | Report the inherited provider lifecycle | No control-policy decision |

## 🔄 4. Lifecycle semantics

The estimator reuses `ObservationProviderStatus`; it does not define a second lifecycle
enum.

```mermaid
stateDiagram-v2
    accTitle: Estimator Contract Lifecycle
    accDescr: The estimator collects initialization measurements before becoming ready, can become stale or invalid, and reset always returns it to the uninitialized state.

    [*] --> UNINITIALIZED: Construct estimator
    UNINITIALIZED --> UNINITIALIZED: Need more measurements
    UNINITIALIZED --> READY: Initialize complete
    UNINITIALIZED --> INVALID: Initialization failure
    READY --> READY: Accept update
    READY --> STALE: Boundary marks stale
    READY --> INVALID: Estimator failure
    STALE --> READY: Accept fresh update
    STALE --> INVALID: Estimator failure
    UNINITIALIZED --> RESET: Request reset
    READY --> RESET: Request reset
    STALE --> RESET: Request reset
    INVALID --> RESET: Request reset
    RESET --> UNINITIALIZED: Reset completes
```

### Initialization

The estimator starts in `UNINITIALIZED`.

Repeated `initialize()` calls are allowed while additional measurements are required.
During that period:

- status remains `UNINITIALIZED`;
- the return value is `None`;
- no `QuadState` is fabricated;
- no truth state is read;
- no controller update is authorized.

Successful initialization returns a valid
`ControllerObservation(source=ESTIMATED)` and transitions to `READY`.

An unrecoverable initialization failure transitions to `INVALID`. It returns `None` if no
concrete state payload exists. If a concrete diagnostic estimate exists, it may return a
`ControllerObservation(validity=False, source=ESTIMATED)`, which the existing adapter must
not expose to the controller.

`update()` before successful initialization is a lifecycle misuse and should fail loudly
through a future contract-level exception rather than silently acting as initialization.
The exact exception type remains an implementation detail to approve before code is added.

### Ready and invalid states

While `READY`, each accepted update may produce a complete observation. An estimator that
cannot maintain a complete usable estimate transitions to `INVALID`; it must not silently:

- retain `validity=True`;
- substitute plant truth;
- return `IDEAL_BENCHMARK`;
- reuse an old observation as if it were current;
- call the controller or actuator policy.

The action taken by the control boundary after an invalid observation remains a separate
policy decision.

### Reset

`reset()` is synchronous:

```text
current status -> RESET -> UNINITIALIZED
```

It clears estimator-owned initialization state, covariance, estimated bias, and retained
history. It does not reset the sensor model, rewind random-number state, modify the plant,
advance time, or initialize from truth.

## ⏰ 5. Timestamp semantics

Two timestamps have distinct meanings:

| Value | Meaning |
| --- | --- |
| `measurement.time_s` | Simulation time at which the sensor sample applies |
| estimator `time_s` argument | Explicit simulation time of the estimator update event |
| `ControllerObservation.timestamp` | Epoch represented by the emitted state estimate |

The frozen candidate rules are:

1. Every timestamp is finite, non-negative simulation time
2. The estimator never reads wall-clock time
3. Accepted measurement timestamps are nondecreasing for the V1 single-stream contract
4. Estimator update time is not earlier than the accepted measurement timestamp
5. Observation timestamp is not later than estimator update time
6. Observation timestamps are nondecreasing across committed observations
7. In the current no-delay synchronous path, all three timestamps are equal

The observation timestamp must describe the estimate epoch, not merely copy the scheduler
callback time. A future delayed or multi-sensor estimator may emit an estimate with an
older epoch unless it explicitly propagates that estimate to the current update time.
Delay handling itself is outside Phase 6-6-4-a.

## 📊 6. Validity, covariance, stale, and bias

### Validity

`validity=True` means the complete state required by the current controller is available
and usable. It does not mean that estimator error is zero or that covariance is below an
unstated threshold.

`validity=False` is allowed only with a concrete complete payload and must be preserved by
the observation boundary. It never authorizes controller consumption.

### Covariance

Covariance is estimator-owned internal state. It is not added to:

- `ImuMeasurement`;
- `ControllerObservation`;
- `ObservationAdapterResult`;
- `ControllerPipeline` input.

A future `EstimatorDiagnostics` contract may expose an immutable covariance snapshot for
logging and validation. That diagnostic path must remain separate from the controller
input and requires a later design decision.

### Stale

The scheduler/control boundary remains the owner of:

- current simulation time;
- stale threshold;
- observation-age calculation;
- the decision to mark an observation stale.

The estimator may report the inherited `STALE` status only after an explicit boundary
notification. It does not read a clock, store observation age, or choose the stale
threshold.

### Bias ownership

Bias responsibilities are separated:

| Bias concept | Owner | Visibility |
| --- | --- | --- |
| Injected sensor truth bias | Sensor model | Hidden from estimator and controller |
| Estimated bias | Estimator private state | Optional future diagnostics only |
| Bias noise parameters | Sensor configuration | Injected at composition; not read from files by estimator |
| Controller bias compensation | Not defined | Not authorized by this design |

The estimator must infer estimated bias from measurements and its algorithmic assumptions;
it must not inspect the sensor model's internal bias state.

## 🏗️ 7. Future estimation layer

The recommended ownership is:

```text
L4 simulation/runner
    -> L3 estimation/
    -> L3 controllers/

L3 estimation/
    -> L1 core/contracts/
    -> L1 core/state/
```

`estimation/**` is therefore proposed as an L3 peer of `controllers/**`, not a child of
`simulation/**` and not part of `core/state/**`.

Rationale:

- estimator algorithms are reusable beyond the simulator;
- L4 simulation may compose both estimator and controller without either importing L4;
- estimator output is consumed before controller execution but estimator does not own
  controller policy;
- shared state and measurement vocabulary already belongs to `core/contracts` and
  `core/state`;
- estimator algorithms do not belong to the physical kernel or actuator layer.

Allowed future dependencies:

```text
estimation -> core.contracts.measurement
estimation -> core.contracts.observation
estimation -> core.state
estimation -> injected typed parameter objects, if separately approved
```

Prohibited dependencies:

```text
estimation -> simulation
estimation -> controllers
estimation -> core.dynamics
estimation -> core.motor
estimation -> core.mixer
estimation -> experiments
estimation -> YAML or ParamLoader
controllers -> estimation
```

Because the current architecture names L3 as the control layer, formally adding
`estimation/**` as an L3 peer requires an architecture ADR and an update to the layer table
before implementation.

## 🧪 8. Test design

No test file is created in this design stage. After contract approval, the proposed file
is:

```text
tests/unit/test_estimator_contract.py
```

The tests use a deterministic fake estimator. They do not contain an EKF, filter,
observer, propagation model, or sensor fusion algorithm.

### Lifecycle coverage

- structural conformance to `EstimatorProtocol`;
- initial status is `UNINITIALIZED`;
- insufficient initialization returns `None` and remains `UNINITIALIZED`;
- successful initialization returns `ESTIMATED`, valid observation and enters `READY`;
- `update()` before initialization fails explicitly;
- valid update remains `READY`;
- unrecoverable failure enters `INVALID`;
- `INVALID` cannot return to `READY` without reset;
- reset clears fake internal state and completes at `UNINITIALIZED`.

### Invalid propagation coverage

- invalid output retains `source=ESTIMATED`;
- invalid output retains `validity=False`;
- invalid output is rejected by `ObservationAdapter`;
- no fallback to `IDEAL_BENCHMARK` occurs;
- no previous observation is silently relabelled as current.

### Timestamp coverage

- initialization observation preserves the estimate epoch;
- update observation timestamps are nondecreasing;
- update time earlier than measurement time fails;
- output timestamp later than update time fails;
- non-finite or negative timestamps fail;
- no wall-clock module is imported.

### Dependency coverage

- protocol input contains a measurement and explicit time, not `QuadState` truth;
- estimator contract does not import `simulation`;
- estimator contract does not import `controllers`;
- estimator contract does not call `ControllerPipeline`;
- estimator contract does not import `core.dynamics`, `core.motor`, or `core.mixer`;
- controller modules do not import `estimation`.

### Evidence limits

These tests would establish interface and lifecycle behavior only. They would not establish:

- estimator correctness;
- observability;
- covariance consistency;
- convergence;
- noise rejection;
- robustness;
- deployability or flight safety.

## ⚠️ 9. Open decisions

| ID | Open item | Candidate decision |
| --- | --- | --- |
| `P6-6-4-O-1` | Public estimator output | Use `ControllerObservation | None`; do not add public `EstimatedState` |
| `P6-6-4-O-2` | Protocol relationship | Specialize `ObservationProviderProtocol[MeasurementT]` |
| `P6-6-4-O-3` | Initialization method | Add explicit repeatable `initialize(measurement, time_s)` |
| `P6-6-4-O-4` | Premature update behavior | Fail loudly through a future contract exception |
| `P6-6-4-O-5` | Timestamp epoch | Output represents estimate epoch and never future time |
| `P6-6-4-O-6` | Covariance | Keep private; defer optional diagnostics contract |
| `P6-6-4-O-7` | Stale ownership | Keep at scheduler/control boundary |
| `P6-6-4-O-8` | Bias ownership | Separate injected truth bias from estimated bias |
| `P6-6-4-O-9` | Layer ownership | Add `estimation/**` as L3 peer of `controllers/**` |
| `P6-6-4-O-10` | Architecture record | Create a new ADR before implementing the protocol |

## 🚫 10. Explicit exclusions and stop condition

Phase 6-6-4-a does not implement or authorize:

- `EstimatorProtocol` code;
- `estimation/**` files;
- EKF, UKF, complementary filter, observer, or sensor fusion;
- covariance propagation;
- GPS, magnetometer, barometer, delay, or dropout;
- controller or `ControllerPipeline` changes;
- simulation, scheduler, runner, or sensor changes;
- baseline, configuration, gain, physics, or result changes;
- new closed-loop experiments.

The next step is human review of the candidate decisions. If approved, a new ADR should
freeze the estimator boundary before any protocol code or estimator implementation is
created.

```text
Phase 6-6-4-a: Design complete, pending review
Estimator contract code: Not implemented
Estimator algorithm: Not implemented
Phase 6-6-4-b: Not entered
```
