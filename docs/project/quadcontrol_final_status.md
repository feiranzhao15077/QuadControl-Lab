# QuadControl Lab — Final Project Status

*Phase 6-6-8 closeout snapshot: documented capabilities and verified boundaries, not a claim of production flight readiness.*

---

## 🎯 Project goal

QuadControl Lab is a modular research platform for studying four-rotor flight-control architecture, rigid-body simulation, deterministic experiments, and the boundary between sensing, estimation, and control.

The project is intentionally organized as a sequence of auditable contracts and small experiments. The final state below records what is implemented and what remains outside the current scope.

## 🏗️ System architecture

```mermaid
flowchart TB
    accTitle: QuadControl Lab final architecture
    accDescr: Truth dynamics produce sensor measurements or a benchmark observation. The selected observation path feeds an unchanged attitude and rate controller, then allocation, actuator state, force mapping, dynamics, and integration return a committed truth state.

    truth_state["Committed QuadState truth"]
    benchmark_provider["IDEAL_BENCHMARK provider"]
    imu_model["IdealImu sensor model"]
    imu_measurement["ImuMeasurement"]
    attitude_estimator["MinimalAttitudeEstimator"]
    estimated_provider["ESTIMATED provider"]
    benchmark_observation["ControllerObservation"]
    estimated_observation["ControllerObservation"]
    adapter["ConsumerObservationAdapter"]
    controller["ControllerPipeline\nattitude + rate"]
    mixer["Mixer allocation"]
    policy["V1 ActuatorPolicy"]
    rotor_model["Rotor state model"]
    motor_mapping["core.motor force mapping"]
    dynamics["Rigid-body dynamics"]
    integrator["Fixed-step RK4"]

    truth_state --> benchmark_provider --> benchmark_observation --> adapter
    truth_state --> imu_model --> imu_measurement --> attitude_estimator --> estimated_provider --> estimated_observation --> adapter
    adapter --> controller --> mixer --> policy --> rotor_model --> motor_mapping --> dynamics --> integrator --> truth_state
```

`IDEAL_BENCHMARK` is the formal V1 runner's explicit benchmark source. The `ESTIMATED` path has standalone observation and attitude-inner-loop assembly evidence; it is not presented as a full-state estimator or as a replacement for the formal benchmark runner.

## 📦 Module responsibilities

| Layer | Responsibility | Boundary kept frozen |
| --- | --- | --- |
| `core/contracts` | Shared observation, measurement, actuator, and consumer contracts | No sensor, estimator, controller, or clock ownership |
| `core/state` | `QuadState` and quaternion/state algebra | No integration, dynamics, or estimation |
| `core/dynamics` | Rigid-body equations and state derivative | Unique owner of rigid-body dynamics |
| `core/motor` / `core/mixer` | Rotor force mapping and wrench allocation | Physical mapping and allocation remain outside runner orchestration |
| `simulation` | Clock, RK4 integration, rotor state, IMU model, scheduler, and formal plant assembly | No estimator algorithm or controller policy |
| `estimation` | Measurement-to-observation contracts and minimal attitude estimation | No truth access, simulation dependency, or controller dependency |
| `controllers` | Attitude/rate control pipeline and existing outer-loop interfaces | No simulation imports; current pipeline consumes a `QuadState`-compatible view |
| `experiments` | Reproducible composition, validation runners, and artifact generation | Experiments do not redefine physics or gains |

## ✅ Implemented capabilities

- Four-rotor rigid-body dynamics simulation.
- Fixed-step deterministic time management and RK4 integration.
- First-order rotor state model with explicit quasi-static behavior.
- IMU measurement model with specific-force semantics and deterministic noise/bias bookkeeping.
- Observation contracts with source provenance, aggregate validity, and field-level validity.
- Minimal attitude estimation from gyro propagation and accelerometer gravity-direction correction.
- Consumer-specific acceptance of partial attitude observations for the attitude/rate inner loop.
- IDEAL benchmark and ESTIMATED observation paths that cannot silently fall back to one another.
- Attitude inner-loop assembly validation without modifying the frozen controller API.

## 🚧 Explicit limits

The current project does not implement or claim:

- EKF or another full-state estimator;
- position or velocity estimation;
- GPS, magnetometer, barometer, or sensor fusion;
- position hold or altitude hold using estimated position/velocity;
- a production-ready sensor timing, latency, or dropout model;
- real-aircraft performance, flight safety, or a global stability/robustness guarantee.

In particular, the minimal estimator's `QuadState` is a structural carrier. Its position and velocity fields are invalid and must not be treated as estimates. `IDEAL_BENCHMARK` is a benchmark-only truth observation, not IMU feedback and not estimator output.

## 🧪 Evidence and reproducibility

The existing artifact index is maintained in [`validation_summary.md`](validation_summary.md). Result files are referenced in place and were not regenerated during closeout.

All formal baseline and deterministic robustness/disturbance artifacts record their observation source, seed/configuration identity, and full-rate time-series evidence. The estimated attitude-inner-loop evidence is currently code- and regression-test based; there is no persisted `results/phase6_estimated_inner_loop/` result set to present as a numeric flight experiment.

## 📚 Project records

- [`quadcontrol_architecture.md`](quadcontrol_architecture.md) — final layer, dependency, and data-flow view.
- [`validation_summary.md`](validation_summary.md) — index of existing validation artifacts and interpretation limits.
- [`../simulation/phase6_status.md`](../simulation/phase6_status.md) — chronological Phase 6 status index.
- [`../architecture.md`](../architecture.md) — historical architecture decisions and phase records.

