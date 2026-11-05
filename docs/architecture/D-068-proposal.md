# D-068 Consumer-Specific Observation Validity

_Architecture decision proposal for Phase 6-6-6-c — decision review pending; implementation reconciled 2026-09-24_

---

## 🔎 Status and scope

| Field | Value |
| --- | --- |
| **Decision status** | Draft Pending Review; not retroactively ratified |
| **Phase** | Phase 6-6-6-c Controller Consumer Validity Boundary |
| **Decision type** | Observation-to-consumer boundary |
| **Implementation status** | Consumer requirements, adapter, and standalone inner-loop connection implemented in later phases |
| **Supersedes** | Nothing; the D-067 complete-only adapter remains available |

The original proposal did not authorize implementation. Later commits added
`ConsumerObservationRequirements`, `ConsumerObservationAdapter`, and
`AttitudeInnerLoopObservationPath` without changing `ControllerPipeline`. The latter
reaches the attitude/rate controller but does not integrate formal plant state.
`V1ClosedLoopRunner` still requires `IDEAL_BENCHMARK`. The decision has not been
retroactively ratified; [D-069](D-069-estimated-attitude-formal-plant-boundary.md)
freezes the next formal-plant boundary.

## 🧭 Context

D-067 correctly made field-level validity explicit while retaining a structural
QuadState carrier. The minimal attitude estimator currently produces:

~~~text
attitude              = VALID
angular_velocity      = VALID
position              = INVALID
velocity              = INVALID
aggregate validity    = False
source                = ESTIMATED
~~~

The current ObservationAdapter exposes a controller state only for a complete
observation. That is safe for the existing full-state controller boundary, but it is
stricter than the actual state dependency of the frozen attitude/rate inner loop.

The architectural question is therefore not whether invalid fields may be fabricated.
They may not. The question is whether a partial observation can be accepted for a
consumer whose declared required fields are all valid.

## 🧪 Audit evidence

The audit used the implementation and tests, not only the earlier design documents.

| Component | Observed state dependency | Evidence |
| --- | --- | --- |
| ControllerPipeline | Reads state.attitude_wb and state.angular_velocity_body_radps; does not read position or velocity | controllers/pipeline.py, step() implementation and module contract |
| AttitudeController | Requires and validates attitude; accepts body rate as part of the frozen call contract, but does not use it for the proportional attitude law | controllers/attitude/controller.py, update() |
| RateController | Consumes body angular velocity, attitude command, collective thrust, and allocation feedback; no position or velocity | controllers/rate/controller.py, update() |
| Pipeline regression | Explicitly asserts that position and velocity do not leak into the inner loops | tests/unit/test_controller_pipeline.py, test_lifecycle__step_reads_only_attitude_and_body_rate |
| Position outer loop | Reads position and velocity and is a different consumer boundary | controllers/position/controller.py, update() |

The targeted controller and V1 closed-loop tests passed during this audit: **148
passed**. A static attribute scan found no runtime access to position_world_m or
velocity_world_mps in pipeline.py, attitude/controller.py, or rate/controller.py.

### Audit conclusion

~~~text
INNER_LOOP_REQUIRED_FIELDS = {
    attitude,
    angular_velocity,
}
~~~

This conclusion is limited to the current attitude/rate ControllerPipeline. It does
not apply to the position or altitude outer loops.

## 🎯 Proposed contract

### Provider validity and consumer requirements are different objects

FieldValidity answers:

> Which fields does this provider currently supply as valid?

ConsumerObservationRequirements answers:

> Which fields must be valid before this particular consumer may receive a state carrier?

Neither object may be derived from the other, and neither may be replaced by the
aggregate ControllerObservation.validity flag.

`FieldValidity.VALID` describes a usable field supplied by the declared
`ObservationSource`, whether that source is truth-labelled `IDEAL_BENCHMARK` or
measurement-derived `ESTIMATED`. Acceptance for a particular consumer additionally
requires every field in its declared `required_fields` to be valid; source provenance
and consumer requirements remain separate decisions.

The implemented immutable requirement shape is:

~~~python
ConsumerObservationRequirements(
    consumer_id,
    required_fields: frozenset[ObservationField],
)
~~~

The field names are the existing observation fields:

~~~text
POSITION
VELOCITY
ATTITUDE
ANGULAR_VELOCITY
~~~

The initial requirement profiles are:

| Requirement profile | Required fields | Intended consumer |
| --- | --- | --- |
| ATTITUDE_INNER_LOOP | ATTITUDE, ANGULAR_VELOCITY | Current attitude/rate ControllerPipeline |
| FULL_STATE_OUTER_LOOP | POSITION, VELOCITY, ATTITUDE, ANGULAR_VELOCITY | Future position/altitude composition |

The requirement belongs to the composition/consumer boundary. The provider remains the
owner of field validity, and the controller remains unaware of both source and
observation metadata.

## 🔗 Proposed adapter semantics

The implemented consumer adapter operation is:

~~~python
ConsumerObservationAdapter.adapt(
    observation: ControllerObservation,
    profile: ConsumerObservationProfile,
) -> ConsumerObservationAdapterResult
~~~

The result is a consumer-scoped acceptance record. Its implemented fields are:

~~~text
accepted
state_view: ConsumerStateView | None
profile
timestamp
source
validity  # unchanged aggregate validity
field_validity
rejection_reason: optional
~~~

The key invariant is:

~~~text
accepted_for_consumer
    = every required field is VALID
~~~

For ATTITUDE_INNER_LOOP, a partial ESTIMATED observation may therefore produce a
controller-facing QuadState carrier because the two required fields are valid. Its
aggregate_validity remains False, its source remains ESTIMATED, and its
position/velocity field validity remains INVALID.

That carrier means:

> accepted for this specific consumer contract

It does not mean:

> a complete valid state estimate

~~~mermaid
flowchart LR
    accTitle: Consumer-specific observation acceptance
    accDescr: An observation is accepted only when every field required by the selected consumer is valid; unused invalid fields remain invalid and no fallback is allowed.

    observation[ControllerObservation<br/>source + field_validity] --> requirement[ConsumerObservationRequirements]
    observation --> check[Adapter requirement check]
    requirement --> check
    check -->|all required fields valid| accepted[Consumer-facing QuadState carrier<br/>accepted for this consumer]
    check -->|required field invalid| rejected[Explicit rejection<br/>no controller state]
    accepted --> metadata[Preserve source timestamp<br/>aggregate validity field validity]
    rejected --> metadata

    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef accepted fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef rejected fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d
    classDef metadata fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class observation,requirement,check contract
    class accepted accepted
    class rejected rejected
    class metadata metadata
~~~

### Failure semantics

If a required field is invalid, the adapter must return an explicit non-accepted result
with no controller state carrier. It must not:

- copy the missing field from plant truth;
- insert a zero placeholder;
- reuse an old field without a separately approved freshness policy;
- change source;
- change aggregate validity;
- switch to IDEAL_BENCHMARK;
- choose whether the upper layer should hold, skip, or terminate.

The last action remains an upper scheduling or policy decision and is outside this ADR.

## 🔒 Boundary decisions proposed for approval

1. **Consumer requirement data structure.** Use an immutable named requirement containing a
   consumer identifier and a set of required observation fields.
2. **Requirement ownership.** The composition/consumer boundary declares requirements;
   providers declare field validity; the adapter evaluates compatibility.
3. **Partial observation.** A partial observation may cross the adapter only when every
   field required by the selected consumer is valid.
4. **Aggregate validity.** ControllerObservation.validity remains the complete-state
   aggregate and stays False for the current attitude-only estimate.
5. **Provenance.** Source, timestamp, and field validity are copied unchanged into the
   consumer result. ESTIMATED cannot be relabelled as IDEAL_BENCHMARK.
6. **Consumer isolation.** Inner-loop and outer-loop requirement profiles are separate;
   passing the inner-loop check must not authorize a position/altitude controller.
7. **Controller API.** ControllerPipeline.step(state: QuadState, ...) remains frozen.
   No controller reads observation metadata or selects a source.
8. **Missing required fields.** The adapter rejects explicitly and leaves the downstream
   action undecided for a later policy decision.

These decisions describe the implemented consumer contract. Their ADR review status
remains pending; implementation alone is not a record of human approval.

## 🧱 Relationship to D-067

This proposal does not rewrite D-067. The two implemented adapters have distinct
contracts:

~~~text
ObservationAdapter: partial -> controller_state = None
ConsumerObservationAdapter with ATTITUDE_INNER_LOOP: required fields valid -> state_view available
ConsumerObservationAdapter with FULL_STATE_OUTER_LOOP: missing position/velocity -> rejected
~~~

D-067 continues to own the meaning of FieldValidity, aggregate validity, the
structural QuadState carrier, and the prohibition on truth/zero filling. D-068 adds a
consumer acceptance question; it does not make a partial observation globally valid.

## 🧪 Verification plan

These assertions have implementation coverage in the current unit and regression
tests; no tests were run during the 2026-09-24 documentation synchronization.

| Test area | Required assertion |
| --- | --- |
| `tests/unit/test_consumer_observation_requirements.py` | Attitude-only requirements accept valid attitude and body rate while position/velocity remain invalid |
| Required attitude | Invalid attitude rejects the consumer |
| Required body rate | Invalid angular velocity rejects the consumer |
| Outer-loop gate | Position/velocity invalid blocks a full-state requirement |
| Provenance | source=ESTIMATED is unchanged after adaptation |
| Aggregate validity | Partial acceptance does not become aggregate validity=True |
| Truth isolation | Adapter has no truth input and performs no zero-fill |
| Architecture regression | Pipeline, attitude, and rate controllers retain no position/velocity runtime dependency |

## 🚫 Non-goals and open implementation gate

The original proposal did not authorize the following work by itself:

- changing ControllerPipeline or any controller;
- implementing an estimator or sensor bridge (later implemented separately);
- replacing IDEAL_BENCHMARK in the runner;
- connecting ESTIMATED to the formal plant closed loop;
- implementing a fallback policy or formal-runner failure-action policy;
- adding position or velocity estimation;
- changing D-067, configs, gains, or simulation code.

The runtime result class and consumer acceptance exist. The formal-runner action after
invalid or stale input is frozen for the first estimated-plant phase by D-069, but
remains unimplemented. The original complete-only adapter continues to enforce D-067.

**Review status:** D-068 still needs explicit ADR ratification. The completed
implementation should be reviewed as evidence, not mistaken for formal-plant validation.
