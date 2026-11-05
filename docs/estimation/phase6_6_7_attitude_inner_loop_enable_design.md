# Phase 6-6-7 Attitude Inner-Loop Enable Design

_Design-only proposal for an ESTIMATED attitude inner-loop boundary — status: Pending human review — 2026-09-20_

> **Historical Design Snapshot (2026-09-24):** This document records an earlier
> design phase. Statements below that the consumer adapter or attitude/rate
> controller connection is missing are historical: both were implemented later.
> See [D-068](../architecture/D-068-proposal.md) for current consumer-boundary
> status and [D-069](../architecture/D-069-estimated-attitude-formal-plant-boundary.md)
> for the formal-plant boundary that remains unimplemented. The original design
> content is retained below.

---

## 🔎 Scope and current result

This document designs the smallest future integration boundary for:

~~~text
ESTIMATED attitude-only observation
    ↓
attitude/rate inner loop
~~~

It does not modify ControllerPipeline, any controller, the simulation runner, the
scheduler, or the outer loop. It does not enable an estimated closed loop.

The current conclusion is:

~~~text
Controller dependency audit:      PASS
Consumer requirement contract:    DONE
Partial-observation adapter:      MISSING
ESTIMATED inner-loop execution:   NOT ENABLED
~~~

## 🧪 Current control-chain dependency audit

### AttitudeController

The current AttitudeController update boundary requires:

- attitude quaternion;
- body angular velocity as part of the frozen call contract;
- attitude reference.

Its control law uses the attitude and reference terms. It does not read position or
velocity.

### RateController

The current RateController update boundary requires:

- body angular velocity;
- attitude-loop command;
- collective thrust;
- allocation feedback.

It does not read position or velocity.

### ControllerPipeline

The current ControllerPipeline reads:

~~~python
state.attitude_wb
state.angular_velocity_body_radps
~~~

It forwards the quaternion to AttitudeController and the body rate to the inner-loop
calls. Its implementation does not access position_world_m or velocity_world_mps.

The existing unit test
test_lifecycle__step_reads_only_attitude_and_body_rate constructs nonzero position and
velocity and verifies that the inner-loop spies receive only attitude and body rate.
The prior full repository validation passed 1098 tests, including this regression.

| Consumer | Required fields | Position/velocity dependency |
| --- | --- | --- |
| Current attitude/rate ControllerPipeline | attitude, angular velocity | None |
| AttitudeController | attitude; body rate call contract | None |
| RateController | angular velocity | None |
| Position/altitude outer loop | full state as composed | Position and velocity required |

Therefore the current frozen inner-loop requirement is:

~~~text
ATTITUDE_INNER_LOOP
    = attitude + angular_velocity
~~~

This result does not authorize the position or altitude outer loop to consume a partial
observation.

## 🎯 ATTITUDE_INNER_LOOP boundary

The proposed consumer boundary is:

| Item | Contract |
| --- | --- |
| Input | ControllerObservation |
| Requirement | ConsumerObservationRequirements ATTITUDE_INNER_LOOP |
| Required valid fields | attitude and angular_velocity |
| Allowed source | ESTIMATED, including the current partial estimator output |
| Position/velocity | Must remain INVALID and must not be fabricated |
| Aggregate validity | Remains False for the partial observation |
| Outer-loop access | Forbidden |

The same ESTIMATED observation must fail the
ConsumerObservationRequirements FULL_STATE_OUTER_LOOP check. Acceptance is scoped to
the selected consumer; it is not a reclassification of the observation as a complete
state.

~~~mermaid
flowchart LR
    accTitle: Attitude inner-loop boundary
    accDescr: A partial estimated observation may be accepted only for the attitude/rate consumer, while the full-state outer loop remains blocked.

    estimated_observation[ESTIMATED partial observation] --> requirement_check[ATTITUDE_INNER_LOOP requirement]
    requirement_check -->|attitude and rate valid| consumer_adapter[Consumer-aware adapter]
    requirement_check -->|position or velocity required| outer_reject[Full-state outer loop rejected]
    consumer_adapter --> state_carrier[Consumer-scoped QuadState carrier]
    state_carrier --> pipeline[Existing ControllerPipeline]
    pipeline --> inner_loop[Attitude and rate controllers]

    classDef estimated fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef boundary fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef rejected fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d
    classDef controller fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f

    class estimated_observation estimated
    class requirement_check,consumer_adapter,state_carrier boundary
    class outer_reject rejected
    class pipeline,inner_loop controller
~~~

## 🔗 ControllerPipeline compatibility

### Direct consumption is not allowed

ControllerPipeline.step(state: QuadState, ...) cannot consume a
ControllerObservation directly. Passing observation.state directly would bypass the
consumer-specific acceptance decision and would make a structural carrier look like a
complete controller input.

That shortcut is prohibited even though the current inner loop happens to read only
valid fields from the partial carrier.

The current generic ObservationAdapter also cannot perform this operation. Its result
contract requires:

~~~text
validity == field_validity.is_complete
invalid or partial result -> controller_state is None
~~~

Consequently, a partial ESTIMATED observation currently stops at the adapter boundary.

### Minimum compatible change

The minimum future change is outside controllers:

~~~text
ControllerObservation
    + ATTITUDE_INNER_LOOP requirements
    ↓
consumer-aware observation adapter
    ↓
consumer-scoped QuadState carrier
    ↓
existing ControllerPipeline.step(state=..., ...)
~~~

ControllerPipeline.step remains unchanged. The adapter or an assembly-layer wrapper is
responsible for proving that the selected consumer's required fields are valid before
exposing the carrier.

## 🧩 ObservationAdapter design options

| Option | Advantages | Risks | Assessment |
| --- | --- | --- | --- |
| Dedicated AttitudeObservationAdapter | Small named path for the first use case | Duplicates D-068 logic and scales poorly to future consumers | Not preferred |
| Consumer-aware adapter with requirements | Reuses D-068, supports inner and outer profiles, one provenance rule | Requires a result contract that separates consumer acceptance from aggregate validity | Recommended |
| Modify ControllerPipeline | Fewer visible layers | Reopens the frozen controller API and moves observation policy into the controller boundary | Forbidden |

The recommended design is a source-neutral consumer-aware adapter. It should consume
the existing ControllerObservation and an explicit ConsumerObservationRequirements
value, then return a result containing:

- consumer acceptance;
- the selected requirement profile;
- a QuadState carrier only when all required fields are valid;
- source;
- timestamp;
- aggregate validity;
- field validity;
- explicit rejection reason when a required field is invalid.

The result must distinguish:

~~~text
accepted_for_consumer = True
aggregate_observation_validity = False
~~~

for an accepted attitude-only partial observation.

The adapter must never:

- read plant truth;
- call an estimator;
- call a controller;
- fill position or velocity;
- replace invalid values with zero;
- change source;
- fall back from ESTIMATED to IDEAL_BENCHMARK.

This is an interface design only. No adapter implementation is authorized in this
phase.

## 📍 Closed-loop prerequisites

The following prerequisites are complete:

| Item | Status |
| --- | --- |
| Attitude field validity contract | DONE |
| Angular velocity field validity contract | DONE |
| Consumer validity contract | DONE |
| MinimalAttitudeEstimator | DONE |
| ESTIMATED provider composition | DONE |
| Standalone measurement-to-observation path | DONE |

The following prerequisites are still missing:

| Missing item | Why it is required |
| --- | --- |
| Controller consumer adapter | Current Adapter rejects partial observations |
| Simulation measurement timing integration | The formal runner must define when measurements and observations are produced |
| Latency policy | The controller boundary must define timestamp age, stale handling, and delayed observation behavior |
| Invalid-observation action | A rejected consumer input must not silently hold, fallback, or terminate without a separate policy |

Until these items are reviewed and implemented, IDEAL_BENCHMARK remains the only formal
runner observation source.

## 🧪 Test plan

The future implementation should add:

~~~text
tests/unit/test_attitude_inner_loop_observation.py
~~~

Required coverage:

1. An ESTIMATED attitude-only observation is accepted for
   ATTITUDE_INNER_LOOP.
2. The same observation is rejected for FULL_STATE_OUTER_LOOP.
3. Invalid attitude rejects the inner-loop consumer.
4. Invalid angular velocity rejects the inner-loop consumer.
5. Invalid position and velocity do not block ATTITUDE_INNER_LOOP.
6. No truth fallback occurs.
7. No zero-fill occurs.
8. Source remains ESTIMATED.
9. Timestamp and field validity remain unchanged.
10. Aggregate validity remains False for the partial observation.
11. Identical observation sequences produce identical consumer decisions.
12. ControllerPipeline.step signature and controller modules remain unchanged.
13. PositionController and AltitudeController are not reachable through this
    attitude-only requirement.

A later regression test should also prove that the formal V1 runner remains on the
explicit IDEAL_BENCHMARK path until a separately approved integration phase.

## 🔒 Recommendation and phase gate

The design recommendation is:

- use a general consumer-aware adapter rather than a one-off attitude adapter;
- keep ControllerPipeline.step(state: QuadState, ...) frozen;
- preserve source and field validity as metadata;
- accept partial ESTIMATED observations only for ATTITUDE_INNER_LOOP;
- reject the same observation for FULL_STATE_OUTER_LOOP;
- define timing and latency before running an estimated closed loop;
- keep IDEAL_BENCHMARK and ESTIMATED paths mutually exclusive at composition time.

This phase is complete as a design proposal only. It does not authorize:

- controller wiring;
- adapter implementation;
- runner or scheduler changes;
- position or altitude control;
- estimated closed-loop experiments;
- estimator expansion;
- gain changes or baseline changes.

**Decision requested:** review the consumer-aware adapter boundary and the missing timing/
latency contracts before Phase 6-6-7-b implementation planning.
