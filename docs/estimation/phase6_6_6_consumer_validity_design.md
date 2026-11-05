# Phase 6-6-6 Consumer Validity Boundary Design

_Architecture audit and implementation proposal — status: Pending human review — 2026-09-20_

> **Historical Design Snapshot (2026-09-24):** This document records an earlier
> design phase. Its future-tense or "not implemented" statements describe that
> phase, not the current code. Consumer requirements and the consumer-scoped
> adapter now exist; see [D-068](../architecture/D-068-proposal.md) for their
> current implementation status and [D-069](../architecture/D-069-estimated-attitude-formal-plant-boundary.md)
> for the still-unimplemented formal-plant boundary. The historical text below is
> retained as a design record.

---

## 🔎 Scope and result

This document records the Phase 6-6-6-c audit of the current controller state
dependencies and proposes the consumer-specific validity boundary. It does not modify
runtime code, connect an estimator, or authorize a closed-loop experiment.

The audit result is:

~~~text
Current inner-loop state requirement:
    attitude + angular_velocity

Current adapter behavior:
    complete observation only

Future attitude-only ESTIMATED path:
    architecturally supportable after D-068 approval and implementation
~~~

## 🧪 Controller dependency audit

### ControllerPipeline

The pipeline implementation reads exactly:

~~~python
state.attitude_wb
state.angular_velocity_body_radps
~~~

It passes the quaternion to AttitudeController and the body angular velocity to both
the attitude-loop call contract and RateController. It does not read
position_world_m or velocity_world_mps. It also does not allocate, integrate, read a
clock, or inspect observation provenance.

The existing regression test
test_lifecycle__step_reads_only_attitude_and_body_rate explicitly constructs nonzero
position and velocity and verifies that only attitude and body rate are recorded by the
inner-loop spies.

### Attitude and rate controllers

AttitudeController.update() requires an attitude quaternion and validates the body
rate argument, but its attitude law uses the quaternion and reference terms; it does
not access position or velocity. RateController.update() uses body angular velocity,
the attitude command, collective thrust, and allocation feedback. Neither controller
has a runtime dependency on world position or world velocity.

The position controller is different: its implementation reads position_world_m and
velocity_world_mps. That is an outer-loop consumer and must not inherit the
attitude-only requirement.

### Audit evidence summary

| Consumer | attitude | angular_velocity | position | velocity |
| --- | ---: | ---: | ---: | ---: |
| Current ControllerPipeline inner loop | required | required | not read | not read |
| AttitudeController law | required | call-contract validation | not read | not read |
| RateController | not directly | required | not read | not read |
| Position outer loop | used by composed outer loop | may be supplied through state | required | required |

The distinction between “required by the pipeline contract” and “used by a specific
control law” is intentional. The pipeline currently requires both attitude and body
rate as the stable inner-loop state boundary.

## 🧭 Two different validity questions

The provider field validity and the consumer requirement must remain separate:

| Concept | Meaning | Owner |
| --- | --- | --- |
| FieldValidity | Which fields this observation provider currently estimates and considers usable | Provider / estimator |
| ConsumerObservationRequirements | Which fields a selected consumer must receive before it may run | Composition / consumer boundary |
| Aggregate ControllerObservation.validity | Whether all observation fields are valid as a complete state | Observation contract |

For the current estimator:

~~~text
provider field validity:
    attitude              = VALID
    angular_velocity      = VALID
    position              = INVALID
    velocity              = INVALID

aggregate observation validity:
    False
~~~

That aggregate value must stay False, even if an attitude-only consumer later accepts
the observation.

## 🔗 Candidate consumer profiles

The proposed profiles are deliberately small and explicit:

| Profile | Required fields | Partial ESTIMATED attitude observation |
| --- | --- | --- |
| ATTITUDE_INNER_LOOP | attitude, angular velocity | Acceptable if both are valid |
| FULL_STATE_OUTER_LOOP | position, velocity, attitude, angular velocity | Rejected |

The requirement is selected at assembly time. It is not inferred from source, and the
controller must not branch on source.

## 🧩 Candidate adapter semantics

The current adapter is deliberately conservative:

~~~text
partial observation -> explicit result with no controller state
complete observation -> controller state available
~~~

The proposed D-068 extension is:

~~~text
ControllerObservation
    + ConsumerObservationRequirements
    ↓
ObservationAdapter
    ↓
all required fields VALID ?
    ├─ yes: consumer-facing QuadState carrier + preserved metadata
    └─ no: explicit rejection, no carrier, no fallback
~~~

If the accepted object remains a QuadState, its meaning must be scoped in the result:

> This carrier was accepted for the selected consumer; it is not a complete estimated
> state.

The result must preserve:

- source;
- timestamp;
- aggregate validity;
- field-level validity;
- the selected consumer requirement;
- explicit rejection reason when required fields are missing.

The adapter may not fill invalid fields, inspect truth, alter source, or call a
controller. The future implementation must separate accepted_for_consumer from
aggregate validity so that partial acceptance cannot be mistaken for a full-state
observation.

## 📐 Future data path

The current formal benchmark path remains unchanged:

~~~mermaid
flowchart LR
    accTitle: Current and future observation consumer paths
    accDescr: The current benchmark path uses a complete truth-labelled observation, while a future estimated path may serve only a consumer whose required fields are valid.

    truth[Committed true QuadState] --> benchmark[IDEAL_BENCHMARK observation]
    benchmark --> adapter_a[ObservationAdapter<br/>consumer requirements]
    measurement[IMU Measurement] --> estimator[Minimal attitude estimator]
    estimator --> estimated[ESTIMATED partial observation]
    estimated --> adapter_b[ObservationAdapter<br/>consumer requirements]
    adapter_a --> inner_a[ControllerPipeline<br/>full benchmark state]
    adapter_b --> inner_b[Future attitude inner loop<br/>only after D-068]
    estimated -.-> outer[Position/altitude outer loop<br/>blocked: missing fields]

    classDef truth fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef estimated fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef boundary fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef blocked fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d

    class truth,benchmark truth
    class measurement,estimator,estimated estimated
    class adapter_a,adapter_b,inner_a,inner_b boundary
    class outer blocked
~~~

The two paths remain mutually exclusive at composition time. An ESTIMATED failure
cannot switch to IDEAL_BENCHMARK.

## 🧪 Test plan for a later implementation

No test files are added in this design-only phase. The future unit and architecture
tests must cover:

1. ATTITUDE_INNER_LOOP accepts attitude and angular velocity when both are VALID.
2. Invalid attitude rejects the attitude inner-loop consumer.
3. Invalid angular velocity rejects the attitude inner-loop consumer.
4. Invalid position and velocity do not block the attitude inner-loop consumer.
5. Invalid position or velocity blocks FULL_STATE_OUTER_LOOP.
6. source=ESTIMATED is preserved.
7. Aggregate validity remains False for the partial observation.
8. The adapter never truth-fills or zero-fills.
9. Adapter output does not call or import a controller.
10. A static architecture regression confirms that the current inner loop has no
    position/velocity runtime dependency.

Planned test locations:

~~~text
tests/unit/test_observation_consumer_requirements.py
tests/architecture/test_controller_state_dependencies.py
~~~

The second path is a proposed architecture-test location only; it is not created by
this task.

## 🔒 Scope gate and recommendation

The audit supports this recommendation:

- allow a future ATTITUDE_INNER_LOOP consumer requirement;
- keep FULL_STATE_OUTER_LOOP blocked until position and velocity are valid;
- preserve ControllerPipeline.step(state: QuadState, ...);
- implement the D-068 adapter extension in a separate approved phase;
- do not replace IDEAL_BENCHMARK or start an estimated closed loop in this phase.

Therefore, attitude-only ESTIMATED inner-loop support is **legally supportable as a
future architecture path**, but it is **not currently enabled**. D-068 must be approved
before changing the current D-067 adapter behavior.

## 🚫 Not implemented

- No controller changes;
- no adapter code changes;
- no estimator changes;
- no runner or scheduler changes;
- no truth or zero filling;
- no position/velocity estimator;
- no closed-loop experiment;
- no new controller API;
- no automatic fallback to IDEAL_BENCHMARK.

See the associated D-068 proposal at
docs/architecture/D-068-proposal.md for the decision package awaiting review.
