# Phase 6 Status Index

_Canonical, concise evidence index for Phase 6 through Phase 6-6-1._

---

This file records delivery evidence and explicit limits. Architecture and theory remain in
their owning documents; this index does not redefine them.

## 📋 Status table

| Stage | Commit | Goal and frozen contract | Verified evidence | Not proved |
| --- | --- | --- | --- | --- |
| Phase 6-0 | `9276ccd` | Separate formal simulation from verification; freeze D-063 module and dependency boundaries | Architecture review and frozen formal-simulation design | Runtime correctness, stability, real-flight validity |
| Phase 6-1 | `8a6557e` | Scaffold the formal simulation package without flight-control behavior | Package boundaries and import skeleton | Dynamics, timing, or closed-loop behavior |
| Phase 6-2-a | `2b25af2` | `SimulationClock`; derive `time_s = step_index * dt_physics_s`; no wall clock | Deterministic advance/reset and exact period checks | Long-duration numerical accuracy beyond tested cases |
| Phase 6-2-b | `ac72d8e` | Independent fixed-step RK4 with explicit `dt` and observable quaternion pre-normalization drift | Generic state advance, invalid input failures, input immutability | Adaptive integration or physical-model validity |
| Phase 6-3-a | `361aec5` | N-rotor `RotorCommand` / `RotorState` contracts | Shape, immutability, and interface contracts | Rotor dynamics |
| Phase 6-3-b | `ac3e38c` | First-order rotor advance; exact `tau_m_s = 0` path and explicit-Euler `tau_m_s > 0` path | Recurrence, monotonic response, invalid-step rejection | Identified real motor/ESC behavior |
| Phase 6-3-c | `485f460` | Freeze `RotorState → omega^2 → core.motor.rotor_forces()` mapping without a second physics wrapper | State-versus-command mapping and force/torque contract | End-to-end plant response |
| Phase 6-4 | `be89c34`, `48aa117` | `IdealImu` / `ImuMeasurement`; deterministic sampling and explicit bias advance | Specific-force signs, zero-noise RNG behavior, repeatability | State estimation or controller feedback from IMU |
| Phase 6-5-a | `5175616` | Aggregate rotor/environment loads, then call `core.dynamics.state_derivative()` | Frame conventions, moment arms, direct core-equation equivalence | Closed-loop behavior |
| Phase 6-5-b | `ac14423` | State-aware RK4 callbacks and zero-order-held plant input | Distinct RK4 stage states, held input, committed-state sensor timing, one clock advance | Real controller/sensor/actuator integration |
| Phase 6-5-c | `f3272c9`, `be9af08` | Formal plant input boundary and actuator-to-state plant assembly | Mixer-independent plant advance through motors, force mapping, dynamics, and RK4 | Observation or allocation-failure policy |
| D-064 observation boundary | `08ce84f`, `1a50244`, `aa6bb5b` | Shared observation contract and validating adapter; explicit provenance | Contract immutability, lifecycle vocabulary, invalid observation rejection | Measurement-to-observation estimator |
| D-065 actuator boundary | `8f798ca`, `0e2f79e`, `2f523ac` | Independent actuator decision contract; V1 `HOLD_LAST_VALID_COMMAND` | Success, first failure, hold, recovery, reset | Safety of the policy or motor-fault handling |
| Phase 6-5-d3-c | `7003a05` | Minimal attitude-only closed-loop benchmark assembly | Single/multi-step execution, reproducibility, explicit source and policy traces | IMU feedback, estimator, outer-loop hold, general stability |
| Phase 6-6-0 | `bf1b77e` | Freeze the Phase 6 validation route before experiments | Seven experiment families and interpretation limits documented | Experimental outcomes |
| Phase 6-6-1 | `36c6aa7`, `2feeb93`, `2a730eb` | Hover and 10-degree roll baseline with four provenance artifacts per case | Reproducible 10 s logs, explicit `IDEAL_BENCHMARK`, no observed allocation failure or motor limiting in those runs | Stability proof, robustness proof, sensor-based feedback, real-flight applicability |

## 🔗 Frozen benchmark data flow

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

`IDEAL_BENCHMARK` is truth-state feedback with explicit provenance. It is not
`ImuMeasurement` feedback, estimator output, sensor fusion, or a deployable observation
architecture.

## ⚠️ Current evidence boundary

All Phase 6 results are finite-scenario simulation evidence. They do not prove global
stability, robustness, guaranteed convergence, physical-model fidelity, or suitability for
a real aircraft. Position and altitude outer-loop behavior, noisy sensing, estimation,
fault injection, motor faults, and Monte Carlo studies remain outside the completed scope.
