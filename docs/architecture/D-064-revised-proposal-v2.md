# D-064 Controller Observation Boundary — Revised Proposal v2

> **Status:** DRAFT — Pending Human Review  
> **Phase:** Phase 6-5 architecture decision design  
> **Nature:** Revised proposal only; not an approved or frozen ADR  
> **Scope:** Observation contract and ownership boundaries only

This document revises the D-064 proposal after human review. It does not approve an
implementation, create a frozen ADR number, modify the existing controller interfaces, or
authorize Phase 6-5-d.

---

## 1. Context

### 1.1 Current formal simulation path

The formal plant, motor, sensor, scheduler, and integrator foundations already exist. The
current truth-to-measurement path is:

```text
QuadState truth
    ↓
IdealImu
    ↓
ImuMeasurement
```

The existing controller chain requires the complete state represented by `QuadState`:

- position in World ENU;
- velocity in World ENU;
- body-to-world attitude quaternion;
- angular velocity in Body FLU.

`ImuMeasurement` contains only:

- simulation timestamp;
- angular velocity in Body FLU;
- specific force in Body FLU.

The missing boundary is therefore:

```text
ImuMeasurement
    ↓
undefined observation/state reconstruction boundary
    ↓
ControllerPipeline
```

### 1.2 Why this is not a data-conversion problem

A single IMU sample cannot be converted statelessly into a complete controller state:

- absolute position is not present;
- absolute velocity is not present;
- attitude requires initialization and time evolution;
- absolute heading is not generally observable from the current IMU alone;
- noise and bias produce accumulated estimation error.

The architecture must distinguish four meanings even when some of them later share the
same numerical layout:

```text
TruthState
    ↓
SensorMeasurement
    ↓
StateEstimate / ControllerObservation
    ↓
Controller input
```

---

## 2. Existing Constraints

### 2.1 Frozen fact — verification is not simulation

D-063 separates the verification layer from formal simulation:

- `experiments/**` may use explicitly declared truth feedback for design verification;
- `simulation/**` must use the formal sensor and observation path;
- verification output is not a formal simulation result;
- formal simulation output is not a substitute for independent verification.

### 2.2 Frozen fact — hidden truth access is prohibited

The default formal simulation path must not be:

```text
TruthState
    ↓
Controller
```

Renaming a truth copy to “observation” does not change its source semantics. Any mode that
accesses truth must be explicit and auditable.

### 2.3 Frozen fact — no estimator currently exists

The current `estimator: ideal` configuration means that an estimator has not been
implemented. It does not identify an existing `IdealEstimator` or `PerfectEstimator`.

An ideal sensor is not an ideal estimator. `IdealImu` produces measurements; it does not
reconstruct position, velocity, attitude, or a complete controller state.

### 2.4 Frozen fact — dependency direction remains downward

Formal simulation may call controllers, but controllers must not depend on simulation:

```text
simulation → controllers     allowed
controllers → simulation     prohibited
```

Consequently, the controller-facing observation contract must not be owned by
`simulation.sensors`.

---

## 3. Scope of This Proposal

### 3.1 In scope

This proposal defines the intended semantics of:

- `ControllerObservation`;
- `ObservationProvider`;
- `ObservationProviderStatus`;
- whole-observation validity;
- observation timestamps and stale-data derivation;
- explicit observation source categories;
- update/read separation;
- shared-contract ownership requirements.

### 3.2 Out of scope

This proposal does not implement or select:

- EKF;
- UKF;
- complementary filter;
- nonlinear observer;
- GPS, magnetometer, or barometer models;
- estimator tuning or covariance models;
- invalid-observation control policy;
- actuator failure policy;
- controller API changes;
- Phase 6-5-d closed-loop assembly.

---

## 4. Proposed Formal Data Flow

### 4.1 Default formal simulation path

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

### 4.2 Prohibited hidden bypass

```text
TruthState
    ↓
Controller
```

The prohibition also covers an adapter that silently copies truth into a controller state
while presenting it as a sensor-derived observation.

### 4.3 Future explicit benchmark path

This proposal does not permanently prohibit an ideal benchmark mode. A future approved
mode may use:

```text
TruthState
    ↓
explicit IDEAL_BENCHMARK provider
    ↓
ControllerObservation
    ↓
Controller
```

Such a mode must be explicit, logged, and reported as ideal-state-feedback benchmarking,
not sensor-based simulation. Hidden truth access remains prohibited.

---

## 5. ControllerObservation

### 5.1 Proposed meaning

**Design proposal:** `ControllerObservation` represents:

> A complete state observation that may legally be supplied to a controller at a specific
> simulation time.

It is not the plant truth state.

`ControllerObservation.state` may have the same numerical structure as `QuadState`, but
the two have different source semantics:

| Object | Meaning |
|---|---|
| `QuadState` used by the plant | Formal simulation truth owned by the plant/integrator |
| `ControllerObservation.state` | Controller-facing state produced by an approved observation source |

Numerical equality in an ideal benchmark does not make these objects semantically
interchangeable.

### 5.2 Proposed minimum data contract

| Field concept | Proposed semantics |
|---|---|
| `state` | Complete position, velocity, quaternion, and body angular velocity required by the current controllers |
| `timestamp` | Simulation time associated with the observation |
| `validity` | Whole-observation validity flag |
| `source` | Observation source category |

The state payload should preserve the existing coordinate and unit conventions:

- position: World ENU, metres;
- velocity: World ENU, metres per second;
- quaternion: scalar-first body-to-world attitude;
- angular velocity: Body FLU, radians per second.

### 5.3 Deliberately excluded fields

The minimum observation contract must not contain:

- wall-clock timestamp;
- stored observation age;
- estimator covariance;
- estimator internal state;
- controller reference;
- `RotorCommand`;
- `AllocationFeedback`;
- sensor bias state.

These exclusions keep the observation contract independent of a specific estimator,
controller implementation, actuator model, and host clock.

### 5.4 Immutability

**Design proposal:** A committed `ControllerObservation` is immutable.

This ensures that:

- controller reads cannot mutate provider output;
- logs and controllers observe the same committed value;
- a held observation is stable across a control interval;
- caller-owned arrays cannot be changed through shared writable references.

---

## 6. Validity Semantics

### 6.1 Whole-observation validity

**Design proposal:** validity is all-or-nothing in the current controller architecture.

`validity = true` means all controller-required state components are available and valid:

- position;
- velocity;
- attitude quaternion;
- body angular velocity.

The contract does not expose partial flags such as:

```text
position valid
velocity invalid
attitude valid
```

The current controllers do not define behavior for partial state, so adding per-field
validity would push estimator policy into the control law.

### 6.2 Invalid observation

`validity = false` means that a normal controller update cannot legally consume the
observation.

D-064 does not decide the control response to invalid data. Possible responses such as:

- skip the controller update;
- hold a previous control output;
- enter a failsafe mode;

remain outside this proposal and require a later decision. Invalid observation must not
be silently replaced with zero state or unmarked stale state.

---

## 7. Timestamp and Stale-Data Semantics

### 7.1 Timestamp

**Design proposal:** Each observation stores one simulation timestamp representing the
time to which its state applies.

The timestamp:

- comes from `SimulationClock` or an explicitly supplied simulation time;
- is never read from a wall clock;
- does not advance when the controller reads the observation.

### 7.2 Age is derived, not stored

Observation age is calculated as:

```text
current SimulationClock time - observation timestamp
```

The observation must not store a second mutable age field. That would create duplicate
time state and could diverge from `SimulationClock`.

### 7.3 Stale threshold ownership

**Design proposal:** The stale threshold belongs to the scheduler/control boundary, not
to `ControllerObservation`.

Rationale:

- staleness depends on the current control time;
- the same immutable observation can be fresh at one event and stale later;
- different control modes may eventually require different freshness limits;
- the observation object should describe data, not scheduling policy.

The threshold value and the response to stale data remain pending human decision.

---

## 8. Observation Source

### 8.1 Proposed source categories

The initial source categories proposed for review are:

| Source | Meaning |
|---|---|
| `ESTIMATED` | Produced from sensor measurements by an estimator/provider without plant-truth access |
| `IDEAL_BENCHMARK` | Produced through explicitly enabled truth access for benchmark comparison |
| `TEST_FAKE` | Produced by a test double and not valid as a formal simulation result |

These names remain subject to human approval.

### 8.2 Source is provenance, not control logic

The source category is intended for:

- logging;
- provenance;
- test assertions;
- result qualification.

Controllers must not branch their control law on the observation source.

### 8.3 IDEAL_BENCHMARK requirements

If a future decision allows `IDEAL_BENCHMARK`, it must:

- be explicitly selected;
- make truth access visible in configuration or assembly;
- be recorded in every run's provenance;
- record whether sensor noise and bias were bypassed;
- mark results as ideal-state-feedback benchmark results;
- never be reported as sensor-based simulation;
- never be silently substituted when an estimator is unavailable.

This proposal permits future consideration of the mode; it does not approve or implement
it.

---

## 9. ObservationProvider

### 9.1 Proposed responsibility

`ObservationProvider` owns the transformation:

```text
SensorMeasurement
    ↓
ObservationProvider
    ↓
ControllerObservation
```

A future estimator may implement this boundary, but D-064 defines only the interface and
semantics, not an estimation algorithm.

### 9.2 Explicit non-responsibilities

`ObservationProvider` does not own:

- controller computation;
- mixer allocation;
- actuator policy;
- plant integration;
- sensor noise generation;
- `SimulationClock` advancement;
- simulation logging.

### 9.3 Update/read separation

**Design proposal:** Provider update and controller read are separate operations.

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

The resulting requirements are:

- provider state advances only at an explicit scheduled boundary;
- controller reads do not advance provider state;
- RK4 derivative stages do not update the provider;
- one control event reads one committed observation;
- a held observation remains unchanged until a later provider update;
- provider operations do not advance `SimulationClock`.

---

## 10. ObservationProviderStatus

### 10.1 Lifecycle state is not observation data

The original proposal placed `initialized` inside `ControllerObservation`. This revision
removes it because initialization belongs to provider lifecycle state.

### 10.2 Proposed lifecycle states

`ObservationProviderStatus` is proposed with four states:

| Status | Meaning |
|---|---|
| `UNINITIALIZED` | Provider has not received or accepted sufficient initialization data |
| `INITIALIZING` | Provider is processing initialization but cannot yet produce a valid observation |
| `READY` | Provider may produce a valid complete observation |
| `FAILED` | Provider cannot currently produce a valid observation because of an explicit failure |

The final names and transition rules remain pending human approval.

### 10.3 Relationship to validity

Provider status and observation validity are distinct:

- status describes provider lifecycle;
- validity describes one committed observation.

`READY` is a necessary candidate precondition for producing `validity = true`, but this
proposal does not yet freeze the complete transition table.

---

## 11. Shared Contract Ownership

### 11.1 Why simulation.sensors must not own the contract

If `ControllerObservation` were owned by `simulation.sensors`, controller code would need
to depend on simulation to name its input contract:

```text
controllers
    ↓
simulation.sensors
```

That would violate the current dependency direction.

### 11.2 Proposed shared-contract direction

The contract should live in a lower, shared contract layer available to both simulation
and controllers:

```text
simulation
    ↓
shared observation contract
    ↑
controllers
```

Candidate package locations for human review are:

- `core/observation/`;
- `core/contracts/observation/`.

The shared layer would own only observation data contracts and lifecycle vocabulary. It
would not own:

- estimator algorithms;
- sensor models;
- controller logic;
- simulation scheduling;
- file or YAML access.

### 11.3 Why a shared contract layer is appropriate

The observation contract describes the boundary between state reconstruction and control;
it is not a simulation implementation detail. Shared ownership provides:

- no controller-to-simulation dependency;
- a single semantic definition of controller-facing state;
- replaceable provider implementations;
- reusable test and logging vocabulary;
- separation of physical truth from controller observation.

The final package location is not decided by this draft.

---

## 12. Controller API Compatibility

### 12.1 Existing API remains unchanged by D-064 v2

The current Phase 3/4 controller interfaces remain frozen. This proposal does not modify
`ControllerPipeline`, outer-loop controllers, or their method signatures.

### 12.2 Future adaptation options

Two future options remain open.

#### Option A — ControllerPipeline directly consumes ControllerObservation

```text
ControllerObservation
    ↓
ControllerPipeline
```

Advantages:

- strongest type-level enforcement;
- truth cannot be passed accidentally as a bare state;
- timestamp and validity are visible at the controller entry point.

Disadvantages:

- modifies a frozen Phase 3/4 interface;
- requires explicit approval and compatibility work;
- may expose orchestration concerns to the controller layer.

#### Option B — A control adapter validates and exposes the state view

```text
ControllerObservation
    ↓
control adapter validates timestamp and validity
    ↓
QuadState-compatible state view
    ↓
existing ControllerPipeline
```

Advantages:

- preserves existing controller interfaces;
- keeps scheduling and freshness checks outside control laws;
- allows controllers to remain independent of simulation.

Disadvantages:

- type enforcement is weaker inside the final call;
- architecture tests must prevent truth from bypassing the adapter;
- adapter ownership must be defined.

D-064 v2 does not choose between these options.

---

## 13. Estimator Relationship

### 13.1 Current scope

No estimator is implemented by this proposal. In particular, it does not introduce:

- EKF;
- UKF;
- complementary filter;
- observer;
- estimator parameters or tuning.

### 13.2 Future extension

A future estimator may be one implementation of `ObservationProvider`:

```text
SensorMeasurement
    ↓
Estimator implementing ObservationProvider
    ↓
ControllerObservation(source = ESTIMATED)
```

That future work will require separate decisions for initialization, sensor availability,
state propagation, failure handling, and validation evidence.

---

## 14. Decision Proposal

The following items are proposed for human approval; they are not yet frozen facts:

1. Introduce `ControllerObservation` as the controller-facing complete-state observation.
2. Give it the minimum semantic fields `state`, `timestamp`, `validity`, and `source`.
3. Use whole-observation validity rather than partial per-field validity.
4. Keep provider lifecycle in `ObservationProviderStatus`, not in the observation object.
5. Define provider status candidates as `UNINITIALIZED`, `INITIALIZING`, `READY`, and
   `FAILED`.
6. Introduce an `ObservationProvider` boundary with separate update and read semantics.
7. Store timestamp but derive age from `SimulationClock`.
8. Place stale-threshold policy at the scheduler/control boundary.
9. Place observation contracts in a shared lower-level contract package, not
   `simulation.sensors`.
10. Keep default formal simulation free of truth pass-through.
11. Permit future review of an explicit, logged `IDEAL_BENCHMARK` mode without approving
    it in this proposal.
12. Do not modify `ControllerPipeline` in D-064 v2.
13. Keep Phase 6-5-d blocked until the observation boundary and a usable provider path are
    approved.

---

## 15. Pending Human Decisions

The following questions must be decided before D-064 can become an accepted ADR:

1. Is the name `ControllerObservation` approved?
2. Is the name `ObservationProvider` approved?
3. Is the four-field minimum contract (`state`, `timestamp`, `validity`, `source`)
   approved?
4. Is whole-observation validity approved?
5. Are the proposed `ObservationProviderStatus` states approved?
6. Should the shared contract live in `core/observation/` or
   `core/contracts/observation/`, or another approved location?
7. Is `IDEAL_BENCHMARK` allowed as an explicit future mode?
8. Are the proposed source categories `ESTIMATED`, `IDEAL_BENCHMARK`, and `TEST_FAKE`
   approved?
9. Is stale-threshold ownership assigned to the scheduler/control boundary?
10. What stale threshold should apply, and where should its value originate?
11. What happens when an observation is invalid or stale?
12. Which component owns provider initialization inputs?
13. What are the allowed provider status transitions?
14. What observation update rate is used relative to sensor and control rates?
15. Which future controller adaptation is preferred:
    direct `ControllerObservation` input or a validating control adapter?
16. If the adapter approach is selected, which package owns that adapter?

---

## 16. Consequences if Approved

If this proposal is approved:

- truth, measurement, provider lifecycle, and controller observation become separate
  concepts;
- controllers do not need to depend on simulation sensor implementations;
- estimator implementations can be added later without redefining controller-facing
  observation semantics;
- ideal benchmark truth access, if later approved, must be explicit and auditable;
- the existing controller APIs remain unchanged until a separate adaptation decision;
- plant-only simulation remains the valid execution scope until a usable provider path is
  approved.

Approval of this proposal alone would not authorize Phase 6-5-d implementation.

---

## 17. Draft Conclusion

```text
D-064 revised proposal v2:
DRAFT — Pending Human Review

Proposed boundary:
SensorMeasurement
    ↓
ObservationProvider
    ↓
ControllerObservation

Estimator implementation:
Not included

Default formal truth pass-through:
Prohibited

Future explicit IDEAL_BENCHMARK:
Eligible for human decision, not approved here

ControllerPipeline modification:
Not included

Phase 6-5-d:
Remains blocked
```
