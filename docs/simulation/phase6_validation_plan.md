# Phase 6-6 Validation Plan

_QuadControl Lab Phase 6-6-0 experiment design — planning only; no experiment is executed by this document._

---

## 📋 Scope and status

This document defines the Phase 6-6 experiment route for the formal simulation stack. It
does not authorize controller tuning, parameter-file changes, new physical models, an
estimator, or changes to the closed-loop architecture.

The experiments use the approved Phase 6 boundaries:

- formal `SimulationClock`, scheduler, RK4 integrator, rotor model, rigid-body plant, and
  V1 closed-loop runner;
- explicit `IDEAL_BENCHMARK` observations for controller-facing closed-loop experiments;
- the approved V1 `HOLD_LAST_VALID_COMMAND` actuator policy;
- existing `IdealImu` only for sensor-output experiments;
- injected experiment values rather than edits to `configs/` or schema files.

> ⚠️ **Interpretation boundary:** Experimental observations are evidence about the tested
> implementation and scenario. They are not analytical proofs of stability, safety,
> real-world fidelity, or robustness outside the declared parameter set.

## 🎯 Shared experimental controls

Every future execution must record the following before results are interpreted:

| Record | Required content |
| --- | --- |
| Code identity | Git commit |
| Vehicle identity | `QuadParams` source hash and schema version |
| Simulation identity | `SimulationParams.baseline_id`, source hash, and schema version |
| Numerical setup | Physics, control, and sensor periods; duration; integrator; quaternion guard |
| Initial conditions | Complete `QuadState` and initial `RotorState` |
| Observation provenance | Explicit `ControllerObservation.source` |
| Actuator setup | `tau_m_s`, actuator policy name, and initial policy state |
| Randomness | Seed and enabled stochastic terms |
| Outcome provenance | Allocation outcomes, actuator decisions, motor limiting, and failed checks |

Common rules:

1. Freeze the experiment specification before the first run; do not adjust gains,
   tolerances, amplitudes, or durations after inspecting a result.
2. Use the existing baseline parameters unchanged. Any injected variation must be recorded
   as an experiment factor and must not be written back to configuration files.
3. Compare results with predeclared metrics. Visual inspection may support diagnosis but is
   not a pass criterion.
4. Keep controller saturation, `AllocationFailure`, motor state limiting, and physical
   model limitations as separate events.
5. Report failed and aborted runs. Do not silently discard infeasible scenarios.

## 📚 Experiment matrix

| ID | Experiment | Primary evidence | Current readiness |
| --- | --- | --- | --- |
| P6E-01 | V1 baseline | Architecture closure and provenance | Ready to specify and run |
| P6E-02 | Hover stability | Formal-plant equilibrium behavior | Ready to specify and run |
| P6E-03 | Attitude step | Inner-loop transient behavior | Ready with fixed reference and thrust |
| P6E-04 | Motor lag sensitivity | Sensitivity to existing first-order rotor lag | Ready through injected `tau_m_s` |
| P6E-05 | IMU noise sensitivity | Sensor-output statistics and determinism | Sensor-only; closed-loop claim blocked |
| P6E-06 | Actuator failure | Allocation and hold-last policy lifecycle | Ready through deterministic failure scenario |
| P6E-07 | Reproducibility | Exact replay under frozen provenance | Ready to specify and run |

## ✍️ Experiment definitions

### P6E-01 — V1 baseline experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Establish one canonical formal-simulation run that proves the approved V1 architecture can execute end to end and produces complete provenance. |
| **Input** | Stationary, level `QuadState`; rotor state initialized explicitly; identity attitude reference; constant collective thrust equal to the baseline hover request; explicit `IDEAL_BENCHMARK` observation mode. |
| **Fixed parameters** | Approved baseline `QuadParams` and `SimulationParams`; RK4; zero external disturbance; `tau_m_s = 0`; zero sensor noise; V1 hold-last actuator policy; unchanged controller gains. |
| **Varied parameters** | None. This experiment is the reference case rather than a sweep. |
| **Output metrics** | Completed physics steps; strictly increasing simulation timestamps; finite-state check; final-state delta; maximum quaternion norm error before and after normalization; observation-source trace; allocation and actuator-decision counts; provenance completeness. |
| **Expected observation** | The run completes deterministically, every controller-facing observation is marked `IDEAL_BENCHMARK`, allocation succeeds for the nominal request, and no hidden fallback or wall-clock time appears. |
| **Forbidden conclusion** | Do not claim hover stability, controller robustness, estimator performance, or real-flight validity from successful architecture execution alone. |

### P6E-02 — Hover stability experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Measure whether the formal closed-loop plant preserves the declared hover equilibrium over a predeclared finite duration. |
| **Input** | Level stationary state at a declared nonzero altitude; identity attitude reference; constant baseline hover collective thrust; balanced initial rotor state or explicitly declared at-rest startup case. |
| **Fixed parameters** | Baseline vehicle and controller parameters; zero disturbance; `IDEAL_BENCHMARK`; RK4 and frozen time steps; `tau_m_s = 0`; unchanged actuator policy. |
| **Varied parameters** | Initial rotor condition only: balanced hover speed versus at-rest startup. Treat these as separate cases, not interchangeable repeats. |
| **Output metrics** | Maximum and final position drift; maximum velocity norm; maximum attitude error angle; maximum body-rate norm; altitude drift; allocation status; actuator-decision status; quaternion norm error. |
| **Expected observation** | The balanced case remains near the formal hover equilibrium within predeclared numerical tolerances. The at-rest case may contain a startup transient but should settle toward the same operating condition if no failure occurs. |
| **Forbidden conclusion** | Do not describe finite-horizon bounded drift as Lyapunov stability, global stability, disturbance rejection, or proof of real vehicle hover. |

### P6E-03 — Attitude step experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Characterize the existing attitude/rate-loop transient through the formal simulation chain without changing gains. |
| **Input** | Level stationary initial state; one fixed nonzero attitude reference applied from the first control boundary; constant baseline hover collective thrust. Run roll and pitch cases separately; include yaw only as an explicitly labeled authority-limited case. |
| **Fixed parameters** | Baseline gains and limits; `IDEAL_BENCHMARK`; zero disturbance; `tau_m_s = 0`; fixed RK4 and scheduling periods; identical initial state across axis cases. |
| **Varied parameters** | Reference axis and a predeclared set of small step amplitudes. Amplitudes must be frozen before execution and must not be reduced after observing saturation or allocation failure. |
| **Output metrics** | Quaternion-based attitude error; body-rate response; rise time; peak error and overshoot; finite-window settling time; final-window mean absolute error; control effort; controller saturation events; allocation outcomes; actuator decisions. |
| **Expected observation** | Feasible small roll and pitch requests produce a bounded transient with decreasing attitude error. Axis coupling and any saturation or allocation failure remain visible in the logs. |
| **Forbidden conclusion** | Do not claim optimal tuning, all-axis decoupling, global convergence, or acceptable yaw performance from one step amplitude or one initial attitude. |

### P6E-04 — Motor lag sensitivity experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Quantify how the existing first-order rotor-state model changes the closed-loop response relative to the quasi-static baseline. |
| **Input** | Reuse the frozen P6E-03 attitude-step scenario and initial conditions. |
| **Fixed parameters** | Controller, mixer, vehicle, integrator, scheduler, collective thrust, reference, seed, and duration; no disturbance; `IDEAL_BENCHMARK`; explicit Euler rotor-state advance already defined by the project. |
| **Varied parameters** | `tau_m_s`: include the exact quasi-static branch `0.0` and a predeclared positive set satisfying `0 < dt_physics_s / tau_m_s < 1`. Values are injected into `RotorDynamicsSpec`, not added to YAML. |
| **Output metrics** | Rotor command-to-state lag; rotor-speed tracking RMSE; attitude rise and settling times; peak attitude/rate error; final-window error; allocation outcomes; motor state limiting; actuator decisions; trajectory difference from `tau_m_s = 0`. |
| **Expected observation** | Positive lag delays rotor-state response and may degrade transient tracking relative to the quasi-static case. The exact size and monotonicity of that degradation remain experimental results. |
| **Forbidden conclusion** | Do not identify an injected `tau_m_s` as a measured real motor constant, validate ESC fidelity, or retune the controller based on this sensitivity sweep. |

### P6E-05 — IMU noise sensitivity experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Verify the existing `IdealImu` noise and bias behavior, deterministic seeding, and measurement sensitivity without pretending that IMU data currently drives the controller. |
| **Input** | A frozen truth-state/acceleration sequence, including stationary hover and one declared attitude-motion sequence; explicit sample timestamps and sensor update periods. |
| **Fixed parameters** | Truth sequence; gravity and frame conventions; sample schedule; `IdealImu` implementation; no estimator; no sensor-to-controller observation conversion. |
| **Varied parameters** | Existing gyroscope noise, accelerometer noise, and bias-random-walk terms over predeclared injected levels; random seed across a predeclared seed set. Zero-noise cases remain exact and must not consume RNG. |
| **Output metrics** | Gyroscope and specific-force error mean, standard deviation, RMSE, and finite-value checks; bias increment statistics versus `sqrt(dt)` scaling; same-seed sequence equality; different-seed sequence distinction; zero-noise exactness. |
| **Expected observation** | Zero-noise output follows the ideal measurement relation exactly; enabled noise changes measurement statistics reproducibly; same seed and inputs reproduce the same sequence. |
| **Forbidden conclusion** | Do not claim closed-loop noise robustness, estimator accuracy, navigation performance, or flight stability. `ImuMeasurement` is not yet a controller state and no estimator is present. |

> 📌 **Execution gate:** P6E-05 may run now only as a sensor-output experiment. A
> closed-loop IMU-noise experiment requires a separately approved measurement-to-observation
> implementation; it must not use an implicit truth bypass or relabel `IDEAL_BENCHMARK`.

### P6E-06 — Actuator failure experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Exercise the approved allocation-failure and V1 hold-last policy lifecycle while preserving failure provenance. |
| **Input** | A nominal closed-loop scenario with at least one successful allocation, followed by a deterministic allocation-failure window and a declared recovery window. Include a separate first-frame-failure case. |
| **Fixed parameters** | Baseline controller and plant; fixed reference and collective thrust; `IDEAL_BENCHMARK`; zero disturbance; unchanged mixer semantics; V1 `HOLD_LAST_VALID_COMMAND` policy. |
| **Varied parameters** | Failure onset step, failure duration, and whether valid command history exists. Failure category remains `AllocationFailure`; motor limiting and controller saturation are recorded separately rather than injected as aliases. |
| **Output metrics** | First failure step; original mixer failure reason and violation index; actuator decision sequence (`ACCEPTED`, `HOLD`, `FAILED`); held-command equality and duration; recovery step; allocation feedback timing; controller integral behavior; state deviation during hold. |
| **Expected observation** | Failure remains visible. With command history, the policy returns the last valid command with `HOLD`; without history, it returns `FAILED` with no command and the formal run fails loudly before plant advance; a later successful allocation replaces command history. |
| **Forbidden conclusion** | Do not label hold-last as safe, fault tolerant, or suitable for hardware. Do not merge allocation failure with controller saturation, motor limiting, or physical-model limitations. |

### P6E-07 — Reproducibility experiment

| Field | Definition |
| --- | --- |
| **Purpose** | Demonstrate exact replay under a frozen software, parameter, initial-state, timing, and seed context. |
| **Input** | Repeat P6E-01 and one nontrivial P6E-03 case from freshly constructed modules. Separately repeat the sensor-only P6E-05 sequence when noise is enabled. |
| **Fixed parameters** | Git commit; both parameter hashes; baseline ID; initial state; reference; duration; all time steps; integrator settings; observation source; actuator policy; random seed. |
| **Varied parameters** | Repetition index only for the primary equality test. Secondary diagnostic comparisons may change exactly one provenance field, such as seed, and must be reported separately. |
| **Output metrics** | Bitwise equality of every committed state, timestamp, observation trace, allocation outcome, actuator decision, rotor state, and final state; for noisy IMU output, bitwise equality of every measurement and bias state under the same seed. |
| **Expected observation** | Fresh assemblies with identical inputs and seed reproduce bitwise-identical outputs in the same declared execution environment. Changing the seed affects only enabled stochastic paths; the zero-noise baseline remains unchanged. |
| **Forbidden conclusion** | Do not claim bitwise identity across unspecified operating systems, CPU architectures, BLAS implementations, Python/NumPy versions, or changed commits and configuration hashes. |

## 📍 Execution order and gates

The recommended execution order is:

1. Freeze the exact P6E-01 specification and logging fields.
2. Run P6E-07 against P6E-01 before interpreting physical behavior.
3. Execute P6E-02 and P6E-03 without tuning.
4. Reuse the frozen P6E-03 case for P6E-04.
5. Execute P6E-05 as sensor-only evidence unless a later ADR authorizes a real
   measurement-to-observation path.
6. Execute P6E-06 with explicit failure and recovery windows.
7. Repeat P6E-07 for every experiment promoted to a regression baseline.

Before any experiment is run, the following remain required design outputs:

- exact scenario amplitudes, durations, and seed sets;
- metric windows and numerical tolerances derived from the frozen model and integrator;
- a logging manifest showing that every required metric is observable;
- explicit pass, fail, and invalid-run criteria;
- confirmation that no requested experiment requires controller tuning, new physics, or
  configuration/schema changes.

This plan stops at experiment design. It does not authorize experiment execution or
Phase 6-6 implementation work.
