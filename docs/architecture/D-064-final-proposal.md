# D-064 Controller Observation Boundary — Final Proposal

> **Status:** Approved
> **Phase:** Phase 6-5 architecture decision
> **Nature:** Approved and frozen architecture decision record
> **Implementation:** Not authorized by this document

This ADR incorporates the human review of D-064 revised proposal v2 and freezes the
controller observation boundary. It does not implement the boundary, modify any controller
API, or authorize Phase 6-5-d.

---

## 1. Context

The formal simulation currently provides:

```text
QuadState truth
    ↓
IdealImu
    ↓
ImuMeasurement
```

The existing control chain requires a complete state containing:

- position in World ENU;
- velocity in World ENU;
- body-to-world attitude quaternion;
- angular velocity in Body FLU.

The missing formal boundary is:

```text
ImuMeasurement
    ↓
observation/state reconstruction boundary
    ↓
ControllerPipeline
```

A single IMU sample cannot be converted statelessly into the complete state required by
the controllers. D-064 therefore defines a semantic boundary between truth, measurement,
controller observation, and controller input. It does not select or implement an
estimator.

---

## 2. Existing Frozen Constraints

The following facts predate D-064 and remain unchanged:

1. D-063 separates verification from formal simulation.
2. Formal simulation must not silently feed plant truth directly to a controller.
3. The project currently has no estimator implementation.
4. An ideal sensor is not an ideal estimator.
5. `simulation/**` may call `controllers/**`, but `controllers/**` must not depend on
   `simulation/**`.
6. All timestamps come from `SimulationClock` or explicitly supplied simulation time;
   wall-clock time is prohibited.
7. The existing Phase 3/4 controller interfaces remain frozen unless a later decision
   explicitly changes them.

---

## 3. Frozen Formal Data Flow

### 3.1 Default formal simulation flow

```text
TruthState
    ↓
SensorModel
    ↓
SensorMeasurement
    ↓
ObservationProvider
    ↓
ControllerObservation
    ↓
Controller
```

### 3.2 Prohibited bypass

```text
TruthState
    ↓
Controller
```

The prohibition includes hidden adapters that copy plant truth into a controller state
while labelling it as sensor-derived observation.

---

## 4. ControllerObservation

### 4.1 Frozen definition

`ControllerObservation` means:

> A complete state observation that may legally be supplied to a controller at a specific
> simulation time.

### 4.2 Truth and observation are different semantic objects

The following constraint is mandatory:

> `ControllerObservation.state` and `QuadState` may have the same data structure, but they
> are not the same semantic object.

In particular:

```text
ControllerObservation.state = plant truth
```

is prohibited in the default formal simulation path.

Numerical equality may occur in a separately declared ideal benchmark, but numerical
equality does not erase source provenance or convert truth into a sensor-derived estimate.

### 4.3 Frozen minimum contract

The frozen minimum contract contains exactly four field concepts:

| Field | Frozen meaning |
|---|---|
| `state` | Complete controller-facing state: position, velocity, quaternion, and body angular velocity |
| `timestamp` | Simulation time to which the observation applies |
| `validity` | Whole-observation usability flag |
| `source` | Observation source category used for provenance |

The state payload reuses the established `QuadState`-like numerical structure instead of
defining a second set of position, velocity, attitude, and rate fields.

### 4.4 Deliberately excluded fields

The frozen minimum contract excludes:

- wall-clock timestamp;
- stored observation age;
- covariance;
- estimator internal state;
- provider initialization state;
- controller reference;
- `RotorCommand`;
- `AllocationFeedback`;
- sensor bias state.

### 4.5 Immutability

A committed observation is immutable. Controller reads, logging, and
zero-order hold must observe the same committed value without writable shared-array
aliases.

---

## 5. Validity

### 5.1 Whole-observation semantics

D-064 adopts whole-observation validity:

```text
validity = true
```

means that every state component required by the current controllers is complete and may
be used:

- position;
- velocity;
- attitude quaternion;
- body angular velocity.

Per-field validity such as `position_valid` or `attitude_valid` is excluded because the
current controllers do not define partial-state behavior.

### 5.2 Invalid observations

`validity = false` means that a normal controller update may not consume the observation.

D-064 does not choose what happens next. Skipping a controller update, holding an output,
or entering a failsafe mode are separate policy decisions. Invalid data must not be
silently converted to zero state or an unmarked previous state.

---

## 6. Observation Source

### 6.1 Frozen categories

| Source | Meaning |
|---|---|
| `ESTIMATED` | Produced from sensor measurements without plant-truth access |
| `IDEAL_BENCHMARK` | Produced with explicitly enabled truth access for benchmark comparison |
| `TEST_FAKE` | Produced by a test double and not valid as a formal simulation result |

### 6.2 Allowed use

`source` is limited to:

- logging;
- provenance;
- experiment classification;
- test assertions.

It must not become a controller-law branch. Control logic such as “use different gains
when source is ideal” is outside the contract and prohibited by this ADR.

### 6.3 IDEAL_BENCHMARK

`IDEAL_BENCHMARK` is permitted only as an explicitly selectable experiment mode. It is not
a production observation source and must not be the default formal simulation source.

When used, it must:

- be selected explicitly;
- make truth access visible in assembly or run configuration;
- be recorded in run provenance;
- record whether sensor noise and bias were bypassed;
- label results as ideal-state-feedback benchmark results;
- state that the result is not sensor-based simulation;
- never be silently substituted when an estimator/provider is unavailable.

---

## 7. Timestamp and Stale Data

### 7.1 Timestamp

Each observation stores the simulation timestamp to which its state applies. It does not
store wall-clock time.

### 7.2 Derived age

Observation age is derived as:

```text
current SimulationClock time - observation timestamp
```

Age is not stored in the observation, preventing a second mutable source of simulation
time.

### 7.3 Stale threshold ownership

The stale threshold belongs to the scheduler/control boundary, not to the
observation object. Staleness depends on current control time and scheduling policy, while
the immutable observation only records when its state was valid.

D-064 does not set the threshold value or decide the response to stale data.

---

## 8. ObservationProvider

### 8.1 Frozen responsibility

`ObservationProvider` owns only:

```text
SensorMeasurement
    ↓
ObservationProvider
    ↓
ControllerObservation
```

A future estimator may implement this boundary.

### 8.2 Explicit non-responsibilities

The provider does not own:

- controller execution;
- mixer allocation;
- actuator policy;
- plant integration;
- sensor noise generation;
- `SimulationClock` advancement;
- logging.

It must not call the controller or mixer as part of producing an observation.

### 8.3 Update and read separation

The frozen lifecycle is:

```text
sensor event
    ↓
provider update
    ↓
immutable ControllerObservation committed
    ↓
zero-order hold
    ↓
controller read
```

The associated constraints are:

- provider state advances only at an explicit scheduled boundary;
- controller reads do not advance provider state;
- RK4 derivative stages do not update provider state;
- one control event reads one committed observation;
- the held observation remains unchanged until a later provider update;
- provider operations do not advance `SimulationClock`.

---

## 9. ObservationProviderStatus

### 9.1 Lifecycle status

Provider initialization belongs to provider lifecycle state, not to
`ControllerObservation`.

The frozen status values are synchronized with the implemented shared contract in
`core/contracts/observation.py`:

| Status | Meaning |
|---|---|
| `UNINITIALIZED` | Required initialization data have not yet been accepted |
| `READY` | The provider may produce a complete valid observation |
| `STALE` | The last committed observation exists but is no longer fresh enough for normal use |
| `INVALID` | The provider cannot currently produce a complete usable observation |
| `RESET` | Reset has been requested or completed; the provider must return to `UNINITIALIZED` before becoming `READY` |

Provider status describes lifecycle; observation validity describes one committed data
item. The two must not be conflated.

### 9.2 Reset semantics

Provider reset may:

- clearing provider internal state;
- clearing provider initialization state;
- returning lifecycle status to the approved pre-initialized condition.

Provider reset must not:

- modify `SimulationClock`;
- modify plant truth;
- modify controller state;
- advance the plant;
- read current truth to manufacture a valid observation;
- silently produce `validity = true`.

Replaying a complete simulation remains a reconstruction concern, not necessarily the same
operation as provider reset.

---

## 10. Observation Update Frequency

D-064 does not require:

```text
sensor rate = observation rate = control rate
```

Future schedules may validly use, for example, a faster IMU rate and a slower controller
rate. The scheduler must eventually define:

- when provider updates occur;
- which measurements are consumed;
- how observations are held between updates;
- when freshness is checked.

Those rate relationships remain a scheduling decision. D-064 freezes only that updates
and reads are separate and use explicit simulation time.

### 10.1 Approved IDEAL_BENCHMARK wiring

The benchmark-only path implemented after this ADR is explicitly frozen as:

```text
committed true QuadState
    ↓
ControllerObservation(source=IDEAL_BENCHMARK)
    ↓
ObservationAdapter
    ↓
numerically identical QuadState
    ↓
ControllerPipeline
```

This is an intentionally labelled truth-state-feedback benchmark. It is permitted only
when the experiment explicitly selects and records `IDEAL_BENCHMARK`. It is not the
default production observation path.

The following distinctions are mandatory:

```text
IDEAL_BENCHMARK
≠ ImuMeasurement feedback
≠ estimator output
≠ sensor fusion
≠ deployable observation architecture
```

The existence of this benchmark path does not establish IMU-based state feedback. No
measurement-to-observation estimator or sensor-fusion bridge is implied.

---

## 11. Shared Contract Ownership

### 11.1 Required dependency shape

The observation contract must be available to simulation and controllers without making
controllers depend on simulation:

```text
simulation
    ↓
shared observation contract
    ↑
controllers
```

The following dependency remains prohibited:

```text
controllers
    ↓
simulation.sensors
```

### 11.2 Approved package location

The approved shared contract location is:

```text
core/contracts/observation.py
```

Rationale:

- `core` already hosts stable cross-layer contracts and physical state definitions;
- the observation contract is shared vocabulary, not a simulation implementation;
- both simulation and controllers may depend downward on the shared contract;
- no estimator algorithm, scheduler behavior, or controller law needs to live there.

The shared contract location would own only:

- `ControllerObservation` semantics;
- observation source vocabulary;
- provider status vocabulary;
- the narrow provider contract if package review confirms that ownership.

It would not own estimator implementations, sensor models, controller logic, scheduling,
logging, or file access.

This ADR approves the package location but does not authorize creating the file.

---

## 12. Controller API Compatibility

D-064 does not modify `ControllerPipeline` or any Phase 3/4 controller interface.

Two future adaptation options remain open.

### Option A — Direct ControllerObservation input

```text
ControllerObservation
    ↓
ControllerPipeline
```

Advantage: stronger type-level enforcement.

Cost: changes a frozen controller interface and requires a separate approval.

### Option B — Validating control adapter

```text
ControllerObservation
    ↓
validate timestamp and validity
    ↓
QuadState-compatible controller view
    ↓
existing ControllerPipeline
```

Advantage: preserves the existing controller API.

Cost: the adapter and architecture tests must prevent direct truth bypass.

D-064 originally left both options open. The later Phase 6-5-d3-a approval selected this
adapter path without changing `ControllerPipeline`; `core/contracts/observation_adapter.py`
implements the validated boundary.

---

## 13. Estimator Relationship

D-064 freezes only the observation boundary. It does not implement:

- EKF;
- UKF;
- complementary filter;
- observer;
- covariance propagation;
- estimator tuning.

A future estimator may implement `ObservationProvider` and produce observations with
source `ESTIMATED`. That work requires a separate implementation plan and approval.

---

## 14. Approved Decision Set

The following items are approved and frozen:

1. Adopt `ControllerObservation` as the controller-facing complete-state observation.
2. Adopt the four-field minimum contract: `state`, `timestamp`, `validity`, and `source`.
3. Permit a `QuadState`-like state structure while enforcing that controller observation
   and plant truth are different semantic objects.
4. Adopt whole-observation validity.
5. Restrict source use to logging, provenance, experiment classification, and tests.
6. Adopt `ObservationProvider` as the measurement-to-observation boundary.
7. Separate provider update from controller read.
8. Adopt `ObservationProviderStatus` with `UNINITIALIZED`, `READY`, `STALE`, `INVALID`,
   and `RESET`, including the transition constraints frozen by the shared contract.
9. Keep initialization state outside `ControllerObservation`.
10. Store observation timestamp and derive age from `SimulationClock`.
11. Assign stale-threshold ownership to the scheduler/control boundary.
12. Allow `IDEAL_BENCHMARK` only as an explicit, logged experiment mode; it is not a
    production observation source and must not be selected by default.
13. Use `core/contracts/observation.py` as the shared contract location.
14. Keep the current `ControllerPipeline` API unchanged in D-064.
15. Defer observation update-rate ratios to later scheduler design.
16. Record that the later Phase 6-5-d3-a approval selected a validating adapter while
    keeping `ControllerPipeline` unchanged.
17. Permit the implemented `IDEAL_BENCHMARK` wiring only as an explicit, provenance-rich
    truth-state-feedback benchmark; it is not IMU feedback, estimator output, sensor
    fusion, or a deployable observation architecture.

---

## 15. Deferred Decisions

The following matters are intentionally not decided by D-064:

1. The source and value of the stale threshold.
2. The policy for invalid or stale observations.
3. Ownership of provider initialization inputs.
4. The observation update schedule and rate relationships.
5. Whether a future stage changes `ControllerPipeline` to consume
   `ControllerObservation` directly instead of the approved validating adapter.

---

## 16. Status and Stop Condition

```text
D-064 final proposal:
Approved

Code implementation:
Not authorized

ADR index registration:
Performed

Estimator implementation:
Out of scope

ControllerPipeline modification:
Not authorized

Phase 6-5-d observation contract, adapter, and benchmark wiring:
Completed in subsequent approved stages
```
