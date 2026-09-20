# D-065 AllocationFailure Actuator Policy

| Field | Value |
| --- | --- |
| **Status** | Approved |
| **Phase** | Phase 6-5 architecture decision |
| **Nature** | Approved and frozen architecture decision record |
| **Implementation** | Not authorized by this document |

---

## 📋 1. Context

The successful allocation path is already defined:

```text
Wrench
    ↓
core.mixer.allocate()
    ↓
AllocationResult
    ↓
RotorCommand
    ↓
SimulationPlant
```

An `AllocationFailure` deliberately contains no rotor-speed command. This protects the
frozen mixer contract: an infeasible wrench cannot be disguised as a clipped, partially
repaired, or zero command. The formal plant likewise accepts only a valid `RotorCommand`.
The unresolved boundary is therefore not another mixer algorithm; it is an explicit policy
decision about what actuator input, if any, follows a reported failure.

```mermaid
flowchart TB
    accTitle: Proposed Actuator Policy Boundary
    accDescr: Controller output reaches the mixer, whose success or failure is interpreted by an independent actuator policy before any rotor command reaches the plant.

    controller[Controller] --> wrench[Requested Wrench]
    wrench --> mixer[Mix allocation]
    mixer --> outcome{Allocation outcome}
    outcome -->|Success| allocation_result[AllocationResult]
    outcome -->|Failure| allocation_failure[AllocationFailure]
    allocation_result --> actuator_policy[ActuatorPolicy]
    allocation_failure --> actuator_policy
    actuator_policy --> actuator_decision[ActuatorDecision]
    actuator_decision --> plant_input[RotorCommand or no plant input]

    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef decision fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef failure fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d
    classDef boundary fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764

    class controller,wrench,mixer,allocation_result,plant_input process
    class outcome decision
    class allocation_failure failure
    class actuator_policy,actuator_decision boundary
```

The target architecture is:

```text
Controller
    ↓
Wrench
    ↓
Mixer allocation
    ↓
AllocationResult | AllocationFailure
    ↓
ActuatorPolicy
    ↓
RotorCommand | explicit no-command outcome
    ↓
PlantInput
```

D-065 first froze the ownership, information flow, lifecycle, and audit requirements.
The later Phase 6-5-d3-b decision selected `HOLD_LAST_VALID_COMMAND` as the V1 failure
action. Section 9 records that amendment and aligns this ADR with the implementation
introduced by commit `2f523ac`.

## 📚 2. Existing frozen constraints

The following decisions predate D-065 and remain unchanged:

1. `core.mixer` owns allocation mathematics and returns exactly
   `AllocationResult | AllocationFailure`.
2. `AllocationFailure` reports `requested_wrench`, `raw_allocation_n0`,
   `violation_index`, and `failure_reason`; it carries no rotor command.
3. Mixer failure must not be hidden, clipped, partially repaired, or silently converted to
   zero (`D-024`, `FB-1` through `FB-4`).
4. `AllocationFeedback` reports the mixer outcome to the rate controller on the next
   control step. `allocation_ok = false` freezes controller integral accumulation without
   clearing it (`D-028`, `D-034`).
5. Failure reason must not become a controller-law branch.
6. An allocation failure is a recorded event, not an implicit simulation termination
   condition (`D-028`, `NF-3`). An experiment may explicitly decide to stop.
7. Discrete actuator state advances once at a scheduled boundary, never inside an RK4
   derivative stage.
8. Simulation time comes only from `SimulationClock` or an explicitly supplied
   `SimulationStep`; wall-clock time is prohibited.
9. `SimulationPlant` consumes a valid `RotorCommand` and does not own the unresolved
   failure policy.

These constraints rule out placing an unreported fallback inside the mixer, motor model,
plant, or controller.

## 🎯 3. Frozen responsibility boundary

### 3.1 ActuatorPolicy responsibilities

`ActuatorPolicy` is the approved independent boundary that:

- consumes the explicit allocation outcome;
- distinguishes success from failure without duck-typing or inferred values;
- applies one human-approved actuator failure policy at a discrete scheduling boundary;
- uses only explicit simulation context and policy-owned history;
- produces an explicit `ActuatorDecision`;
- preserves the original `AllocationFailure` for feedback and logging;
- exposes whether the decision used the new allocation, prior command, fallback command,
  no command, or an explicit stop request;
- remains deterministic for identical inputs, policy state, and simulation step.

On success, the policy may authorize conversion of the valid allocation into the next
`RotorCommand`. On failure, it must make the absence of a new valid allocation visible;
the selected action must never be relabelled as successful allocation.

### 3.2 Explicit non-responsibilities

`ActuatorPolicy` does not belong to and must not be implemented as hidden behavior inside:

- `controllers/**`;
- `core/mixer/**`;
- `core/motor/**` or `simulation/motors/**`;
- `simulation/runner/**`.

It is an independent strategy layer. A future composition root may inject and invoke it,
but invocation does not make the runner the owner of the policy.

The policy must not:

- alter the requested `Wrench` and retry allocation silently;
- manufacture an `AllocationResult`;
- modify controller references, gains, integrals, or anti-windup state;
- calculate thrust, torque, rotor dynamics, or rigid-body dynamics;
- advance motor state, plant state, sensor bias, controller state, or
  `SimulationClock`;
- decide inside an RK4 derivative callback;
- collapse unrelated limitation events into one fault flag.

### 3.3 Scheduling boundary

The policy decision occurs once after allocation and before the discrete actuator update:

```text
control event
    ↓
controller produces Wrench
    ↓
mixer returns AllocationResult | AllocationFailure
    ↓
ActuatorPolicy decides once
    ↓
accepted RotorCommand or explicit non-command outcome
    ↓
motor state advances once
    ↓
PlantInput is held through RK4 stages
```

It must not be reevaluated for RK4 `k1`, `k2`, `k3`, or `k4`.

## 🔍 4. Failure and limitation taxonomy

Four event classes remain separate. They must not be represented by a single `fault`,
`saturated`, or `limited` flag.

| Event class | Owner and detection point | Meaning | Required separation |
| --- | --- | --- | --- |
| **Allocation failure** | `core.mixer` | Requested wrench has no command under the frozen allocation policy | Input to `ActuatorPolicy`; retains `failure_reason` and raw allocation evidence |
| **Motor state limiting** | `simulation.motors` using limits owned by `core.motor` | Rotor state advancement requested or reached a defined motor-state bound | Reported by rotor-step limitation semantics; not allocation success/failure |
| **Controller saturation** | Controller layer | A controller command or internal channel reached a controller-owned limit | Remains controller status; not a motor or allocation event |
| **Physical model limitation** | Model/assembly validation boundary | A requested behavior lies outside the declared model or parameter validity boundary | Reported as a model limitation or explicit error; never converted into actuator saturation |

The same simulation step may contain more than one event class. For example, a controller
may saturate and the resulting wrench may still cause allocation failure. Logging must
retain both events independently rather than selecting one “root fault” flag.

Recommended future log channels are conceptually distinct:

```text
controller_saturation
allocation_outcome
actuator_policy_decision
motor_state_limiting
physical_model_limitation
```

The names and concrete log schema remain outside this proposal.

## 📊 5. Candidate policy analysis

The options below are retained as the original design comparison. The later amendment in
Section 9 selects Option A for V1; the other options remain unselected.

### 5.1 Option A — Hold previous actuator command

When allocation fails, reuse the last valid `RotorCommand` for the next actuator update.

| Criterion | Analysis |
| --- | --- |
| **Safety** | Preserves continuity but may sustain thrust or torque that is no longer appropriate. It is unsafe on the first failure unless an initial valid command is explicitly defined. A stale-command duration limit would itself be another policy decision. |
| **Reproducibility** | Deterministic if previous-command ownership, first-frame behavior, and failure duration are explicit and resettable. Hidden history would make replay ambiguous. |
| **Architecture compatibility** | Compatible only in the independent policy layer. The mixer still reports failure and the plant still receives a valid command. The decision must be logged as “held previous,” not “allocation succeeded.” |
| **Controller integral state** | The policy must not touch it. `AllocationFeedback(allocation_ok=false)` still reaches the rate controller on the frozen one-step path and freezes integration. |
| **Simulation continuity** | Continuous plant advancement is possible, but the commanded actuation is stale. Recovery semantics and maximum hold duration require separate approval. |

### 5.2 Option B — Safe zero command

When allocation fails, issue an explicitly constructed zero command.

| Criterion | Analysis |
| --- | --- |
| **Safety** | “Zero” is not intrinsically safe for an airborne vehicle and may conflict with a positive idle-speed floor. Whether it means zero rotor speed, zero thrust, or an idle command must be defined. |
| **Reproducibility** | Deterministic once the exact command, rotor count, units, and validity against motor bounds are frozen. |
| **Architecture compatibility** | Compatible only if the fallback is a valid `RotorCommand` created by the policy and explicitly marked as fallback. It must not be returned by the mixer or presented as an `AllocationResult`. |
| **Controller integral state** | The controller still consumes failure feedback and freezes the rate-loop integral. The policy must not reset controller state because zero was chosen. |
| **Simulation continuity** | Allows the plant and clock to continue, but may create a discontinuous actuator command and rapid loss of lift. Motor dynamics determine state response; the policy must not bypass them. |

### 5.3 Option C — Reject current step

Reject actuator advancement for the current step because no valid new command exists.

| Criterion | Analysis |
| --- | --- |
| **Safety** | Avoids inventing a fallback command, but “reject” is incomplete unless the state and time semantics are defined. It cannot silently mean hold, zero, or skip physics. |
| **Reproducibility** | Reproducible only if rejection has an exact outcome: no command, no state advance, raised boundary error, or experiment-level pause. Each choice yields a different trajectory. |
| **Architecture compatibility** | A typed no-command decision is compatible with the policy boundary, but the current plant requires valid input. Skipping clock or physics advancement would conflict with existing scheduler semantics and needs separate approval. |
| **Controller integral state** | Failure feedback still freezes integration if another control step occurs. Rejection must not roll back or recompute the controller step. |
| **Simulation continuity** | Usually breaks normal step continuity unless another explicit layer resolves the no-command outcome. Therefore it is not a complete executable policy by itself. |

### 5.4 Option D — Terminate simulation

Request that the experiment stop after recording the failure and policy decision.

| Criterion | Analysis |
| --- | --- |
| **Safety** | Prevents further simulated evolution but does not define a physical actuator response. It is an experiment-control action, not an actuator command. |
| **Reproducibility** | Deterministic if the stop point, final log commit, and exit semantics are explicit. |
| **Architecture compatibility** | Automatic termination inside the policy would violate `D-028/NF-3`. At most, the policy could emit an explicit stop request that an experiment-level authority had independently enabled. |
| **Controller integral state** | No direct mutation is allowed. The controller simply receives no later update if the run ends. |
| **Simulation continuity** | Ends continuity by design. The failure step’s logging and whether its plant integration occurs must be frozen before this option could be approved. |

### 5.5 Option E — Injected fallback command profile

Use a separately supplied, explicit fallback command or profile, such as a validated idle
command. This differs from Option B because the fallback is injected rather than assumed to
be zero.

| Criterion | Analysis |
| --- | --- |
| **Safety** | Can represent a vehicle-specific choice, but terms such as idle, hover, or controlled descent require explicit physical and control definitions. A static “hover” command is not safe for arbitrary attitude or mass. |
| **Reproducibility** | Deterministic when the fallback command, activation conditions, provenance, and any time evolution are explicit inputs. A time-varying profile must use simulation time only. |
| **Architecture compatibility** | Fits the independent policy layer and parameter injection discipline, but no new config/schema is authorized. It must pass the same command validation as any other `RotorCommand`. |
| **Controller integral state** | Failure feedback remains unchanged. The fallback must not feed fictitious allocation success to release the integral gate. |
| **Simulation continuity** | Can continue the plant with a defined command, but transitions into and out of the profile may be discontinuous unless separately specified. |

### 5.6 Comparative summary

| Option | Produces command | Preserves plant stepping | Needs history | Conflicts with frozen rule if implicit |
| --- | --- | --- | --- | --- |
| **A. Hold previous** | Yes, previous valid | Yes | Yes | Yes; failure must remain visible |
| **B. Safe zero** | Yes, newly constructed | Yes | No | Yes; mixer may not silently emit zero |
| **C. Reject step** | No | Not necessarily | No | Yes; scheduler semantics cannot be guessed |
| **D. Terminate** | No | No | No | Yes; automatic termination violates `NF-3` |
| **E. Injected fallback** | Yes, explicit fallback | Yes | Depends on profile | Yes; fallback must not impersonate allocation success |

No candidate is safe or complete without additional policy decisions. A future decision
must select or reject V1 behavior explicitly rather than infer it from the table.

## 🔄 6. Lifecycle requirements

The policy lifecycle is stateful even when a selected action appears simple, because first
failure, repeated failure, and recovery do not have equivalent context.

```mermaid
stateDiagram-v2
    accTitle: Actuator Policy Lifecycle
    accDescr: Proposed lifecycle distinguishes startup, valid operation, first and repeated allocation failures, recovery, and reset without selecting a concrete actuator action.

    [*] --> NoValidCommand: Construct or reset
    NoValidCommand --> Active: Allocation succeeds
    NoValidCommand --> FirstFailure: First allocation fails
    Active --> FirstFailure: Allocation fails
    FirstFailure --> RepeatedFailure: Next allocation fails
    RepeatedFailure --> RepeatedFailure: Failure continues
    FirstFailure --> Recovered: Allocation succeeds
    RepeatedFailure --> Recovered: Allocation succeeds
    Recovered --> Active: Decision committed
    Active --> NoValidCommand: Reset
    FirstFailure --> NoValidCommand: Reset
    RepeatedFailure --> NoValidCommand: Reset
    Recovered --> NoValidCommand: Reset
```

### 6.1 First allocation failure

The first failure must distinguish whether a previous valid command exists. Option A is
undefined when no valid command has ever been committed. A final decision must define the
startup outcome without fabricating success or reading plant truth.

### 6.2 Consecutive failures

Every failed allocation remains a distinct recorded event. A policy may own a consecutive
failure count or the step of the last valid command, but it must not infer elapsed time from
wall clock. Any timeout, escalation, or latch requires explicit approval and simulation-time
semantics.

### 6.3 Recovery

A later `AllocationResult` is evidence that the current wrench is allocatable; it does not
automatically decide whether a latched fallback should release. The final policy must state
whether recovery is immediate, requires consecutive successes, or requires an explicit
reset. The successful mixer result and recovery decision must both remain visible.

### 6.4 Reset

Policy reset may clear policy-owned history, including a remembered command, consecutive
failure count, latch, and last-decision metadata. Reset must not:

- modify `SimulationClock`;
- modify controller or `AllocationFeedback` state;
- modify mixer or motor state;
- modify plant truth;
- manufacture a valid previous command;
- emit a command unless a scheduled decision is subsequently requested.

The final ADR must decide whether reset returns to `NoValidCommand` and whether an initial
command is injected separately.

### 6.5 Logging

Each policy decision should be recorded at the discrete decision boundary with at least:

- `step_index` and simulation `time_s`;
- the original `AllocationResult | AllocationFailure` identity;
- failure reason and mandatory mixer evidence when failure occurred;
- selected policy action;
- command provenance (`new allocation`, `previous valid`, or `fallback`) when a command is
  emitted;
- source step of a held command;
- consecutive-failure count if the approved policy uses one;
- recovery or latch transition;
- whether an experiment-level stop was requested.

Logging must retain the separate event classes from Section 4. It must not reinterpret a
fallback command as achieved wrench or successful allocation.

## 🔗 7. Approved future contract

`ActuatorDecision` is approved as the future result contract of `ActuatorPolicy`. This ADR
freezes four required field concepts without authorizing their implementation:

| Field concept | Frozen semantics |
| --- | --- |
| `actuator_command` | The explicit actuator command selected for the plant, or `None` when the later-approved policy produces no command. Presence does not imply allocation success. |
| `decision_status` | The policy decision category. It distinguishes accepted allocation, fallback, held command, rejection, or another future-approved outcome without collapsing unrelated events into one fault flag. Concrete enum values remain deferred with the V1 action. |
| `failure_reason` | The original allocation failure reason when the decision follows `AllocationFailure`; `None` on an allocation-success decision. It must not be rewritten to describe controller saturation, motor limiting, or physical-model limits. |
| `timestamp_context` | Simulation-time context identifying when the decision applies, including explicit step/timestamp provenance. It must derive from `SimulationStep` or `SimulationClock`, never wall clock. |

The future policy call is conceptually:

```python
ActuatorPolicy.decide(
    allocation_outcome,
    previous_actuator_state,
    simulation_step,
) -> ActuatorDecision
```

An implementation may require an explicit policy context containing:

```python
ActuatorPolicyContext(
    previous_valid_command,
    previous_actuator_state,
    previous_decision,
    consecutive_failure_count,
)
```

`previous_actuator_state` alone is insufficient for Option A because motor state and the
last commanded value are different when `tau_m_s > 0`. If hold-last remains a candidate,
the prior valid command must be explicit rather than reconstructed from rotor state.

Frozen contract invariants:

- `actuator_command` is present only when the decision emits a valid command;
- `decision_status` makes command provenance and non-command outcomes explicit;
- `failure_reason` preserves the allocator's reason and does not become an all-purpose
  fault field;
- `timestamp_context` contains simulation-time provenance and no duplicated mutable time;
- a fallback never changes the original allocation outcome;
- all retained arrays or command objects are immutable or defensively copied;
- the decision contains no merged all-purpose fault flag;
- `simulation_step` supplies all time information;
- `decide` runs once per allocation boundary, not once per RK stage.

The shared contract and V1 implementation now define the concrete status vocabulary and
policy-owned command history. Alternative policies and their exception semantics remain
deferred.

## ⚠️ 8. Consequences and unresolved decisions

### 8.1 Benefits of the independent boundary

- Mixer mathematics remains pure and unchanged.
- Controller anti-windup semantics remain independent from physical fallback behavior.
- Motor dynamics receive only explicit valid commands.
- Runner remains a composition root rather than a safety-policy owner.
- Failure behavior becomes replaceable, testable, and attributable.
- Simulation results can state exactly which fallback behavior influenced the trajectory.

### 8.2 Costs and risks

- The policy is stateful if it remembers commands, counts failures, or latches recovery.
- Every candidate requires explicit first-frame and recovery semantics.
- A policy that continues the plant can produce physically dangerous behavior while still
  being architecturally correct; naming a command “safe” does not establish safety.
- A stop request crosses into experiment orchestration and must not be confused with an
  actuator command.
- A future logging schema must represent several independent event classes.

### 8.3 Remaining items requiring human decision

1. May an experiment explicitly authorize termination, and at what point is the failure
   step committed?
2. What is the final logging schema for allocation outcome and actuator decision?
3. How are `tau_m_s = 0` and `tau_m_s > 0` tested under each future alternative action?
4. Does a no-command decision outside V1 pause, fail loudly, or require an upstream
   experiment policy?

## 📍 9. Approved decision set

The following architecture decisions are approved and frozen:

1. Introduce `ActuatorPolicy` as an independent strategy boundary between allocation
   outcome and actuator command.
2. Keep policy ownership outside controller, mixer, motor, runner, and plant physics.
3. Preserve `AllocationResult | AllocationFailure` without rewriting either outcome.
4. Preserve `AllocationFeedback` as the only frozen mixer-to-rate-controller anti-windup
   channel; actuator policy does not modify controller integral state.
5. Require one policy decision per discrete allocation boundary and prohibit policy calls
   inside RK4 stages.
6. Adopt `ActuatorDecision` as the future contract with the required field concepts
   `actuator_command`, `decision_status`, `failure_reason`, and `timestamp_context`.
7. Keep allocation failure, motor state limiting, controller saturation, and physical model
   limitation as separate event classes.
8. Assign first failure, repeated failure, recovery, reset, and logging lifecycle management
   to `ActuatorPolicy`.
9. Select `HOLD_LAST_VALID_COMMAND` as the V1 allocation-failure action with these exact
   semantics:
   - allocation success stores the new valid `RotorCommand` and returns `ACCEPTED`;
   - allocation failure with command history returns the last valid `RotorCommand` and
     returns `HOLD`;
   - allocation failure without command history returns `FAILED` with no fabricated
     `RotorCommand`;
   - a subsequent allocation success replaces the stored command and returns `ACCEPTED`.
10. Preserve the original `AllocationFailure` event and failure reason on every failure.
    A held command is not mixer clipping, allocation success, or controller saturation.
11. Keep zero-command, reject-step, terminate-simulation, and injected-fallback behavior
    unselected for V1.
12. Record implementation of the approved V1 policy in
    `core/contracts/actuator_policy.py` at commit `2f523ac`.

## 🚫 10. Status and stop condition

```text
D-065:
Approved

ADR index registration:
Performed

ActuatorPolicy implementation:
V1 HOLD_LAST_VALID_COMMAND implemented by commit 2f523ac

Controller / mixer / motor / runner changes:
Not authorized

Config / schema changes:
Not authorized

Phase 6-5-d observation/actuator contracts and minimal benchmark assembly:
Completed in subsequent approved stages
```

This document records the architecture contract and the later V1 policy selection. It
does not authorize another fallback strategy or reinterpret a held command as successful
allocation.
