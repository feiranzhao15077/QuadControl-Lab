# Phase 6 Estimation Status

| Field | Value |
| --- | --- |
| **Phase** | Phase 6-6-6-d consumer validity contract implementation |
| **Status** | Consumer requirements and pure satisfaction check implemented; adapter and benchmark remain unchanged |
| **Current observation source** | `IDEAL_BENCHMARK` in the formal V1 runner |
| **Estimator source** | `ESTIMATED`, partial observation only |
| **Controller connection** | Not implemented |

## 🧭 Current boundary

The implemented estimation path is contract-complete but intentionally not connected to
the formal controller loop:

```mermaid
flowchart LR
    accTitle: Phase Six Estimation Boundary
    accDescr: An IMU measurement can produce a partial estimated observation, while the current formal benchmark still uses an explicitly labelled ideal truth observation.

    imu[ImuMeasurement] --> estimator[MinimalAttitudeEstimator]
    estimator --> estimated[ControllerObservation<br/>ESTIMATED<br/>partial validity]
    estimated --> adapter[ObservationAdapter]
    adapter --> blocked[Controller connection<br/>not enabled]

    truth[Committed true QuadState] --> benchmark[ControllerObservation<br/>IDEAL_BENCHMARK<br/>all fields valid]
    benchmark --> v1_adapter[ObservationAdapter]
    v1_adapter --> v1_controller[V1 benchmark controller path]

    classDef measurement fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef estimated fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d
    classDef benchmark fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12
    classDef deferred fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d

    class imu measurement
    class estimator,estimated estimated
    class truth,benchmark benchmark
    class adapter,v1_adapter,v1_controller,blocked deferred
```

The two sources are deliberately not interchangeable:

| Source | Field validity | Meaning | Current use |
| --- | --- | --- | --- |
| `IDEAL_BENCHMARK` | position, velocity, attitude, angular velocity all `VALID` | Explicit committed-truth benchmark observation | Formal V1 runner |
| `ESTIMATED` | attitude and angular velocity `VALID`; position and velocity `INVALID` | Minimal IMU-derived partial estimate | Contract and boundary tests only |

`ControllerObservation.state` remains a `QuadState` structural carrier. For an estimated
partial observation, invalid carrier fields are not estimates and are blocked by the
adapter from reaching a controller.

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
- Estimator-to-controller connection
- Replacing `IDEAL_BENCHMARK` in the formal runner
- Estimator closed-loop experiments
- Formal provider composition in the runner
- Runtime switching between observation paths
- Runner integration
- Controller integration
- Estimated closed-loop execution
- ControllerPipeline integration
- Estimated closed-loop control
- Consumer-aware `ObservationAdapter` acceptance
- Estimated inner-loop controller integration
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
- the composition root, not a provider or estimator, owns construction and injection of
  the sensor, provider/estimator, and adapter graph;
- `IDEAL_BENCHMARK` and `ESTIMATED` are mutually exclusive assembly-time paths, and
  estimated failure never falls back to the benchmark path.
- The composition skeleton injects the estimator into the estimated provider; the provider
  does not create a sensor or controller.
- The standalone production-path harness is the only component that connects truth to
  `IdealImu`; the estimator and estimated provider receive measurements only.

Passing these audits proves provenance and contract separation only. It does not prove
full-state observability, estimator accuracy, controller performance, convergence, or
flight readiness.

The consumer validity contract is implemented, but the current `ObservationAdapter`
still rejects partial observations. No estimator replacement or closed-loop connection
is authorized by this status document.

## 🔗 Integration status

### ✅ Done

- Standalone `ImuMeasurement → MinimalAttitudeEstimator → ControllerObservation`
  pipeline
- `ControllerObservation → ObservationAdapter` verification
- `ESTIMATED` provenance and partial field-validity propagation
- Deterministic replay and timestamp-boundary checks
- Explicit separation from the existing benchmark provider

## 🧩 Consumer validity design

The current controller audit found that the frozen attitude/rate ControllerPipeline
requires only attitude and angular_velocity from QuadState. Position and velocity are
not read by that inner loop, but they remain required by the position/altitude outer
loop.

The D-068 boundary now has an implemented pure contract separating provider field
validity from consumer requirements. A partial ESTIMATED observation satisfies the
ATTITUDE_INNER_LOOP requirement when attitude and angular velocity are valid, but its
aggregate observation validity remains False. The current adapter still rejects partial
observations under D-067; no controller-facing runtime semantics have been changed.

The proposed design is documented in
[phase6_6_6_consumer_validity_design.md](phase6_6_6_consumer_validity_design.md) and
[D-068-proposal.md](../architecture/D-068-proposal.md). Both remain pending review.

### ⏳ Not done

- Controller integration
- Flight closed loop
- Full-state estimation
- Replacing `IDEAL_BENCHMARK` in the formal runner
- Provider composition and runner integration
- Estimated closed-loop control

The standalone pipeline is an independent contract verification chain. It does not call
`ControllerPipeline`, advance a simulation, modify a `QuadState` input, or authorize
Phase 6-6-5.
