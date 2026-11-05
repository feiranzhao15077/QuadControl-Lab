# Phase 6 Estimation Status

| Field | Value |
| --- | --- |
| **Phase** | Phase 6-6-7c implementation; D-069 formal-plant design freeze |
| **Status** | Estimated observation reaches the attitude/rate controller in a fixed-state harness; formal estimated plant feedback remains unimplemented |
| **Current observation source** | `IDEAL_BENCHMARK` in the formal V1 runner |
| **Estimator source** | `ESTIMATED`, partial observation only |
| **Controller connection** | Implemented for the standalone attitude/rate path; not connected to the formal plant |

## 🧭 Current boundary

The implemented estimated path reaches the unchanged attitude/rate controller through
`ConsumerObservationAdapter`, but it does not integrate the formal plant:

```mermaid
flowchart LR
    accTitle: Phase Six Estimation Boundary
    accDescr: An IMU measurement can produce a partial estimated observation, while the current formal benchmark still uses an explicitly labelled ideal truth observation.

    imu[ImuMeasurement] --> estimator[MinimalAttitudeEstimator]
    estimator --> estimated[ControllerObservation<br/>ESTIMATED<br/>partial validity]
    estimated --> adapter[ConsumerObservationAdapter<br/>ATTITUDE_INNER_LOOP]
    adapter --> inner_controller[Attitude and rate controller]
    inner_controller --> blocked[Formal estimated plant feedback<br/>not enabled]

    truth[Committed true QuadState] --> benchmark[ControllerObservation<br/>IDEAL_BENCHMARK<br/>all fields valid]
    benchmark --> v1_adapter[ObservationAdapter]
    v1_adapter --> v1_controller[V1 benchmark controller path]

    classDef measurement fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef estimated fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef benchmark fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef deferred fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d

    class imu measurement
    class estimator,estimated,adapter,inner_controller estimated
    class truth,benchmark,v1_adapter,v1_controller benchmark
    class blocked deferred
```

The two sources are deliberately not interchangeable:

| Source | Field validity | Meaning | Current use |
| --- | --- | --- | --- |
| `IDEAL_BENCHMARK` | position, velocity, attitude, angular velocity all `VALID` | Explicit committed-truth benchmark observation | Formal V1 runner |
| `ESTIMATED` | attitude and angular velocity `VALID`; position and velocity `INVALID` | Minimal IMU-derived partial estimate | Standalone attitude inner-loop assembly, without state integration |

`ControllerObservation.state` remains a `QuadState` structural carrier. For an estimated
partial observation, invalid carrier fields are not estimates. The complete-only
`ObservationAdapter` blocks the carrier; `ConsumerObservationAdapter` may expose it
only to the attitude/rate consumer after checking its required fields.

## ✅ Completed

- D-064 controller observation contract
- D-066 observation-provider boundary
- D-067 field-level observation validity
- Shared `ImuMeasurement` contract
- `EstimatorProtocol`
- Explicit estimator lifecycle: `initialize`, `update`, `reset`
- Explicit provider lifecycle: `initialize`, `update`, `reset`
- Minimal attitude estimator with quaternion propagation
- Gravity-direction attitude correction
- `ESTIMATED` provenance
- Partial validity propagation and adapter blocking
- Truth-isolation and benchmark-separation tests
- Provider composition design: assembly-time path selection, ownership, provenance, and reset boundaries
- Provider composition skeleton with explicit source binding and lifecycle delegation
- Observation production path validation: `IdealImu → ImuMeasurement → MinimalAttitudeEstimator → EstimatedObservationProvider`
- Consumer validity contract: provider `FieldValidity` is evaluated against explicit consumer requirements
- `ATTITUDE_INNER_LOOP` and `FULL_STATE_OUTER_LOOP` requirement profiles
- Pure `observation_satisfies()` decision without source fallback or field filling
- `ConsumerObservationAdapter` with explicit consumer-scoped acceptance
- Estimated observation path reaching the existing attitude/rate controller
- Fixed-state comparison harness recording `state_was_integrated=False`

Relevant implementation commits:

```text
fb36f3a  feat(contracts): add field-level observation validity
1d09399  feat(estimation): implement minimal attitude estimator
00922d3  test(estimation): add attitude estimator verification
```

## ⏳ Not done

- Position estimation
- Velocity estimation
- EKF or UKF
- General sensor fusion
- GPS, magnetometer, or barometer integration
- `ESTIMATED` feedback driving the formal plant
- Dynamic IMU acceleration context and explicit initial held input in the runner
- Formal-runner freshness/source/field rejection policy
- Persisted estimated formal-plant experiment artifacts
- Runtime switching between observation paths (excluded by D-069)
- Controller retuning or gain changes

## 🔒 Audit conclusions

The current estimator satisfies the intended boundary:

- it consumes `ImuMeasurement`, not plant truth;
- it emits `source=ESTIMATED` only;
- it marks position and velocity invalid;
- it does not fall back to `IDEAL_BENCHMARK`;
- it does not import `simulation`, `experiments`, or `controllers`;
- `ObservationAdapter` does not supplement invalid fields;
- the existing V1 benchmark remains unchanged;
- the experiments assembly layer combines sensor, estimator, provider, adapter,
  controller, and plant; the provider composition root selects and injects the
  provider/estimator but does not independently construct the entire graph;
- `IDEAL_BENCHMARK` and `ESTIMATED` are mutually exclusive assembly-time paths, and
  estimated failure never falls back to the benchmark path.
- The composition skeleton injects the estimator into the estimated provider; the provider
  does not create a sensor or controller.
- The standalone estimated inner-loop assembly passes truth only to `IdealImu`;
  the estimator and estimated provider receive measurements only.

These audits prove provenance, contract separation, and controller-boundary assembly.
They do not prove formal-plant estimated-feedback performance, full-state
observability, convergence, or flight readiness.

The complete-only `ObservationAdapter` still rejects partial observations. The newer
`ConsumerObservationAdapter` accepts a partial observation for `ATTITUDE_INNER_LOOP`
when its required fields are valid. The formal V1 runner remains benchmark-only.

## 🔗 Integration status

### ✅ Done

- Standalone `ImuMeasurement → MinimalAttitudeEstimator → ControllerObservation`
  pipeline
- `ControllerObservation → ObservationAdapter` verification
- `ESTIMATED` provenance and partial field-validity propagation
- Deterministic replay and timestamp-boundary checks
- Explicit separation from the existing benchmark provider
- Consumer-scoped adapter and standalone attitude/rate controller connection

## 🧩 Consumer validity design

The current controller audit found that the frozen attitude/rate ControllerPipeline
requires only attitude and angular_velocity from QuadState. Position and velocity are
not read by that inner loop, but they remain required by the position/altitude outer
loop.

The D-068 boundary now has an implemented pure contract separating provider field
validity from consumer requirements. A partial ESTIMATED observation satisfies the
ATTITUDE_INNER_LOOP requirement when attitude and angular velocity are valid, but its
aggregate observation validity remains False. The consumer-scoped adapter and
standalone controller path are implemented; the complete-only D-067 adapter retains
its original behavior.

The historical design is documented in
[phase6_6_6_consumer_validity_design.md](phase6_6_6_consumer_validity_design.md) and
[D-068-proposal.md](../architecture/D-068-proposal.md). Their decision review remains
pending despite later implementation. The first formal-plant boundary is frozen in
[D-069](../architecture/D-069-estimated-attitude-formal-plant-boundary.md).

### ⏳ Not done

- Estimated feedback driving the formal plant
- Full-state estimation
- Dynamic sensor context and freshness gate in the formal runner
- Estimated formal-plant comparison and persisted results

The standalone attitude path does call `ControllerPipeline`, but its comparison
harness does not advance a simulation state. It cannot be cited as formal-plant
estimated-feedback evidence.
