# Phase 6-6-4-b Minimal Attitude Estimator Design

| Field | Value |
| --- | --- |
| **Status** | Design Pending Review |
| **Phase** | Phase 6-6-4-b |
| **Scope** | Contract and architecture design only |
| **Input** | `core.contracts.measurement.ImuMeasurement` |
| **Intended output** | `ControllerObservation(source=ESTIMATED)` |
| **Implementation** | Not authorized in this phase |

This document defines the smallest future attitude-estimation boundary. It does not
implement an estimator, EKF, sensor fusion pipeline, controller change, or new sensor
model. It inherits D-064 and D-066; neither decision is reopened here.

## 🧭 1. Estimator boundary

The proposed data boundary is:

```mermaid
flowchart LR
    accTitle: Minimal Attitude Estimator Boundary
    accDescr: An IMU measurement enters an attitude estimator, which produces an explicitly estimated controller observation without reading plant truth or calling a controller.

    measurement[ImuMeasurement] --> attitude_estimator[AttitudeEstimator]
    attitude_estimator --> estimated_observation[ControllerObservation<br/>source = ESTIMATED]
    estimated_observation --> adapter[ObservationAdapter]
    adapter --> controller[ControllerPipeline]

    truth[Plant truth] -.->|forbidden| attitude_estimator
    controller -.->|forbidden| attitude_estimator

    classDef contract fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#3b0764
    classDef process fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a5f
    classDef forbidden fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d

    class measurement,estimated_observation contract
    class attitude_estimator,adapter,controller process
    class truth forbidden
```

The estimator owns the transformation from an explicit measurement to an attitude
estimate. It does not own the sensor model, plant dynamics, controller, scheduler, or
simulation clock.

### 1.1 In scope

- Quaternion attitude propagation from body-frame gyro measurements
- Gravity-vector correction from accelerometer specific force
- Explicit initialization and reset behavior
- Explicit measurement timestamps and positive update intervals
- Private estimator bias bookkeeping, if a later implementation enables it
- A future `ESTIMATED` observation provenance

### 1.2 Out of scope

- EKF, UKF, complementary-filter implementation, or covariance propagation
- GPS, magnetometer, barometer, or any additional measurement source
- Position or velocity estimation
- Sensor fusion beyond the gyro/gravity attitude mechanism described here
- Controller, mixer, motor, scheduler, runner, or plant changes
- Truth-state access or truth-state fallback

The phrase “gravity correction” denotes the attitude estimator's use of the IMU's
specific-force direction. It does not authorize a general multi-sensor fusion layer.

## 🧮 2. Minimum estimator state

The future implementation should use the repository's frozen frame and quaternion
conventions:

| Quantity | Proposed representation | Ownership |
| --- | --- | --- |
| Attitude estimate | `q_hat_wb = [w, x, y, z]`, scalar first, Body FLU → World ENU | Estimator |
| Corrected angular rate | `omega_hat_b` in Body FLU, rad/s | Derived at update time |
| Gyro bias estimate | `b_hat_g_b`, Body FLU, rad/s | Private estimator state |
| Previous measurement time | `t_prev_s` | Private estimator bookkeeping |
| Lifecycle | `ObservationProviderStatus` | Provider boundary |

The quaternion is always represented as a body-to-world rotation and is renormalized
after a numerical propagation or correction. The estimator must not use Euler angles as
its internal attitude state. Euler angles remain derived display quantities only.

The minimum state does not include position, velocity, motor state, controller state,
or plant truth. `omega_hat_b` is computed from the current gyro measurement and private
bias estimate; it is not a second integrated attitude state.

## 🔄 3. Gyro propagation

For a measurement at `t_k`, the proposed corrected rate is:

```text
omega_hat_b,k = omega_meas_b,k - b_hat_g_b,k
```

The frozen quaternion kinematics use the repository convention:

```text
q_dot_wb = 0.5 * q_wb ⊗ [0, omega_hat_b]
```

For the minimum deterministic design, the future implementation should use an explicit
first-order update over the measurement interval:

```text
dt_k = t_k - t_(k-1)
q_propagated = q_previous + dt_k * q_dot_wb
q_next = normalize(q_propagated)
```

This is a numerical propagation rule, not a claim of an exact continuous-time solution.
The normalization is numerical state protection; it is not an observation correction,
controller action, or truth alignment.

The estimator must reject a negative or non-finite interval. Duplicate timestamps must
not silently consume a propagation step; the initial contract should reject `dt_k <= 0`
after initialization. All timing comes from `ImuMeasurement.time_s` or an explicitly
supplied simulation timestamp. Wall-clock APIs are forbidden.

## 🧭 4. Accelerometer gravity correction

`ImuMeasurement.specific_force_body_mps2` is specific force in Body FLU. In the current
World ENU convention, stationary flight has:

```text
gravity_world = [0, 0, -g]
specific_force_body = [0, 0, +g]  when q_wb is identity
```

The proposed correction uses only the direction of a gravity-dominated measurement:

```text
u_meas_b = specific_force_body / ||specific_force_body||
u_pred_b = R_wb(q_hat)^T * [0, 0, 1]
```

The correction error is the deterministic vector alignment error between `u_meas_b`
and `u_pred_b`. A future implementation may apply a bounded body-frame roll/pitch
correction through quaternion composition, followed by normalization. The sign and
small-angle convention must be locked by the gravity-alignment tests before code is
written.

The correction must have the following semantic limits:

- It corrects roll and pitch from the gravity direction.
- It does not correct absolute yaw; yaw is unobservable without another heading source.
- It does not infer position, velocity, or linear acceleration.
- It must reject or gate measurements whose norm is not compatible with the configured
  gravity-dominated condition; it must not force an arbitrary correction during strong
  translational acceleration.
- It must not read the true acceleration supplied to the sensor model.

The gain, acceptance band, and any acceleration-rejection rule are estimator parameters
for a later implementation review. This design does not add YAML keys or select tuning
values.

## 🧷 5. Bias ownership

Bias ownership is separated by layer:

| Bias | Owner | Visibility |
| --- | --- | --- |
| Injected gyro bias used to generate a sensor sample | Sensor model | Private to the sensor model |
| Estimated gyro bias `b_hat_g_b` | Attitude estimator | Private estimator state |
| Controller bias state | Controller | Not introduced by this design |

The estimator must never inspect, reset, or mutate the sensor model's hidden injected
bias. It only receives the measurement contract. A future estimator may maintain an
estimated gyro bias, but the adaptation law is not part of this phase. The bias estimate
must not be added to `ControllerObservation`; the observation carries the corrected
attitude/rate view, not estimator diagnostics.

For the minimum implementation contract, the initial bias must come from an explicit
estimator initialization/calibration input or an explicitly approved zero initial value.
It must never be inferred from plant truth or from a private sensor field.

## 🚦 6. Initialization, reset, and timestamp semantics

### 6.1 Initialization

The estimator begins in `UNINITIALIZED`.

The proposed first-sample procedure is:

1. Validate finite gyro, finite specific force, and finite non-negative measurement time.
2. Require a gravity-dominated specific-force norm before accepting a gravity alignment.
3. Construct roll and pitch from the measured gravity direction.
4. Use an explicit yaw convention because accelerometer gravity does not observe yaw.
5. Set the previous timestamp to the accepted measurement timestamp.
6. Transition to `READY` only when the estimator has a usable attitude and angular-rate
   estimate.

The default yaw convention should be an explicit zero-yaw reference, documented as an
arbitrary initialization datum rather than an observed heading. A later heading source
would require a separate design decision.

No initialization path may query `QuadState`, the runner, the plant, or a sensor's hidden
bias. If initialization data are insufficient, the estimator remains uninitialized and
does not fabricate a state.

### 6.2 Update

After initialization, each accepted measurement must have a strictly increasing
timestamp. The estimator computes `dt` from consecutive measurement timestamps and emits
the observation timestamp equal to the accepted measurement timestamp. It must not keep
a second independent simulation-time counter.

Out-of-order, duplicate, non-finite, or negative timestamps are explicit contract
failures. No wall-clock time, sleep, `datetime`, `time`, or performance counter may be
used.

### 6.3 Reset

`reset()` is synchronous and estimator-local:

```mermaid
stateDiagram-v2
    accTitle: Attitude Estimator Lifecycle
    accDescr: The estimator starts uninitialized, becomes ready after a valid gravity-based initialization, and returns to uninitialized after reset.

    [*] --> UNINITIALIZED: Construct
    UNINITIALIZED --> UNINITIALIZED: Insufficient measurement
    UNINITIALIZED --> READY: Accept initialization
    READY --> READY: Accept timestamped update
    READY --> INVALID: Contract or numerical failure
    INVALID --> RESET: Reset requested
    READY --> RESET: Reset requested
    UNINITIALIZED --> RESET: Reset requested
    RESET --> UNINITIALIZED: Reset completes
```

Reset clears the quaternion estimate, private bias estimate, previous timestamp, and
initialization accumulators. It must not rewind or advance `SimulationClock`, modify
plant truth, reset the sensor RNG, modify controller state, or silently produce an
`IDEAL_BENCHMARK` observation.

## 📦 7. ControllerObservation output semantics

The intended estimator-to-observation payload is:

| `ControllerObservation.state` field | Attitude estimator status | Allowed meaning |
| --- | --- | --- |
| `attitude_wb` | Valid after accepted initialization and finite update | Estimated body-to-world quaternion |
| `angular_velocity_body_radps` | Valid after an accepted gyro measurement | Bias-corrected or explicitly uncorrected estimated body rate |
| `position_world_m` | Unestimated / invalid | No position estimate is produced |
| `velocity_world_mps` | Unestimated / invalid | No velocity estimate is produced |
| `timestamp` | Valid for an accepted measurement | Measurement/estimate epoch in simulation time |
| `source` | Required | `ObservationSource.ESTIMATED` |

### 7.1 Important D-064 compatibility constraint

D-064 defines `ControllerObservation.validity` as **whole-observation validity**, not a
per-field validity mask. Its `state` field also uses the immutable `QuadState` numerical
structure. Therefore an attitude-only estimator cannot honestly emit a full
`validity=True` controller observation while position and velocity remain unavailable.

The following are explicitly forbidden:

- filling position or velocity from plant truth;
- inserting zero values and calling them estimates;
- inserting stale values without a frozen policy;
- marking the complete observation valid merely because the attitude controller reads
  only quaternion and angular velocity today;
- silently changing `ControllerObservation` into a partial-validity object.

Under the current contract, the estimator may maintain an internal attitude estimate,
but a controller-facing observation must remain `None` during incomplete initialization
or explicitly invalid when a concrete incomplete payload is represented. The exact
attitude-only handoff requires a later ADR for one of:

1. a dedicated attitude observation contract with field-level validity; or
2. a controlled extension of `ControllerObservation` that preserves D-064 provenance
   and makes required fields explicit.

This phase does not choose or implement either option. Consequently, this design does
not authorize connecting the attitude estimator to the existing `ControllerPipeline`.

## 🔒 8. Dependency audit

The future implementation location is `estimation/**`, as a Layer 3 peer of
`controllers/**` and above the shared core contracts.

### 8.1 Allowed dependencies

```text
estimation/**
    -> core/contracts/measurement.py
    -> core/contracts/observation.py
    -> core/state/quaternion.py
    -> core/state (only for an approved observation payload)
```

The composition root may connect:

```text
simulation.sensors -> core.contracts.measurement
estimation         -> core.contracts.measurement
estimation         -> core.contracts.observation
simulation.runner  -> sensor / estimator / adapter composition
```

### 8.2 Forbidden dependencies

```text
estimation -> simulation
estimation -> controllers
estimation -> ControllerPipeline
estimation -> core.dynamics
estimation -> core.motor
estimation -> core.mixer
estimation -> experiments
estimation -> ParamLoader / YAML
estimation -> plant truth / QuadState truth source
```

In particular, `estimation/**` must not import `simulation.sensors` merely to access an
implementation class, and it must not accept a truth `QuadState` as an alternate input.
Only the measurement contract crosses the estimator input boundary.

## 🧪 9. Contract test design

No test file is created in this design phase. The future unit test target is:

```text
tests/unit/test_estimator_contract.py
```

Tests should use a deterministic fake `ImuMeasurement` sequence and a contract-level
test double. They must not instantiate the plant, controller, runner, or a real sensor
model.

| Test group | Required evidence |
| --- | --- |
| No truth access | Estimator construction/update accepts measurement and explicit time only; import/dependency scan finds no simulation, controller, or truth source dependency |
| Deterministic replay | Identical measurement values and timestamps produce bitwise-identical quaternion, rate, status, source, and timestamp outputs |
| Reset | Reset clears estimate/timestamp/bias lifecycle; replaying the same sequence reproduces the same outputs |
| Timestamp | Measurement time is the sole update epoch; invalid, duplicate, and out-of-order times fail explicitly |
| Gravity alignment | Stationary `specific_force_body_mps2` aligns estimated body-up with World ENU up; roll/pitch correction has the frozen sign |
| Yaw behavior | Gravity correction does not invent or correct absolute yaw |
| Gyro propagation | Constant Body FLU rate follows the stated quaternion recurrence and remains normalized |
| Initialization | Insufficient gravity data produces no fabricated valid observation |
| Invalid propagation | Non-finite or rejected measurements never become `validity=True` or an `IDEAL_BENCHMARK` fallback |
| Boundary purity | No controller call, clock advance, truth read, sensor-bias access, or simulation import occurs |

The gravity test must distinguish attitude correction from truth comparison: it may use a
known synthetic measurement sequence, but it must not provide the estimator with a true
`QuadState`.

## ⚠️ 10. Open design decisions

The following items require human review before estimator implementation:

| ID | Question | Current proposal |
| --- | --- | --- |
| `P6-6-4b-O-1` | How can attitude-only validity cross D-064? | Add a dedicated partial/attitude observation contract or a separately approved extension |
| `P6-6-4b-O-2` | Initial yaw | Explicit zero-yaw datum; not an observed heading |
| `P6-6-4b-O-3` | Gyro bias initialization | Explicit calibration input or approved zero; never truth/sensor-private access |
| `P6-6-4b-O-4` | Bias adaptation | Defer adaptation law; keep estimate private |
| `P6-6-4b-O-5` | Gravity correction gain/gate | Freeze in estimator implementation design after contract approval |
| `P6-6-4b-O-6` | Duplicate timestamps | Reject after initialization; no silent no-op |
| `P6-6-4b-O-7` | Covariance/quality output | Keep private; no covariance field in `ControllerObservation` |
| `P6-6-4b-O-8` | Invalid observation action | Defer to the controller-boundary policy; no fallback in estimator |

## 🚫 11. Explicit stop condition

Phase 6-6-4-b design is complete when this document is reviewed. This task does not
authorize:

- creating `estimation/**`;
- implementing `AttitudeEstimator`;
- implementing EKF, complementary filter, or sensor fusion;
- changing `ControllerObservation` or `ControllerPipeline`;
- wiring `IdealImu` to a controller;
- modifying simulation, baseline, gains, configs, or experiments.

**Status: Design Pending Review. Estimator implementation is not started.**
