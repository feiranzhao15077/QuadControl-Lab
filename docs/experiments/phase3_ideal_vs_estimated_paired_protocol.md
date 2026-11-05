# Phase 3.1 IDEAL vs ESTIMATED paired experiment protocol

_Historical Phase 3.1 design snapshot. Its blocker table records the state at
that freeze and is retained for traceability. Current formal requirements and
readiness are in [the Phase 3.3 protocol](phase3_formal_paired_experiment_protocol.md)._

---

## 📋 Objective and interpretation

The paired experiment will measure how replacing the observation source changes a
finite simulated closed-loop trajectory when plant, controller, actuator, mixer,
numerical method, initial condition, and reference are held fixed. It compares no
controller algorithms and proves neither stability nor real-flight capability.
Only simulation-based, scenario-limited conclusions may follow a future authorized run.

The independent variable is exactly `observation_source`:

| Run mode | `ControllerObservation.source` | Observation construction |
| --- | --- | --- |
| `IDEAL_BENCHMARK` | `IDEAL_BENCHMARK` | Committed plant truth, explicitly marked as benchmark truth |
| `ESTIMATED_ATTITUDE_LOOP` | `ESTIMATED` | Committed state and preceding held input → `SensorContext` → noiseless `IdealImu` → `MinimalAttitudeEstimator` → consumer adapter |

Both paths use the same [ControllerObservation contract](../../core/contracts/observation.py).
The estimated observation has valid attitude and angular velocity but invalid
position and velocity; aggregate full-state validity need not be true. The
attitude-inner-loop consumer checks its required fields and source before calling the
same `ControllerPipeline`. Neither controller logic nor gains branch on source.

```mermaid
flowchart LR
    accTitle: Paired Observation Source Comparison
    accDescr: One shared configuration builds two fresh plant and controller assemblies; only the path that supplies controller observations differs.

    config[Shared paired config] --> ideal_truth[IDEAL truth observation]
    config --> estimated_sensor[ESTIMATED sensor and estimator]
    ideal_truth --> observation[ControllerObservation]
    estimated_sensor --> observation
    observation --> controller[Same controller configuration]
    controller --> plant[Same plant configuration]
```

## 🔒 Fixed variables and setup

Use only [load_paired_config and build_paired_experiments](../../experiments/simulation/paired_configuration.py)
as the future paired composition root. Load the existing physical and numerical
parameter files once; construct two *fresh* stateful assemblies from the same
`PairedExperimentConfig`. Call `assert_pair_parity` immediately before any future
execution. Do not treat the legacy standalone baseline CLI or the Phase 2.5 short
test fixture as a matched pair.

| Layer | Frozen source and value rule |
| --- | --- |
| Plant | Same `QuadParams` object, `RigidBodyDynamics`, geometry, mass, inertia, motor mapping, and exact `NoDisturbance` environment |
| Actuator | Same `FirstOrderRotorModel`, `RotorDynamicsSpec(tau_m_s=0.0)`, `V1ActuatorPolicy`, and initial hover rotor state derived from `QuadParams` |
| Controller and mixer | Fresh `ControllerPipeline` instances built from the same attitude/rate settings and inertia; same `core.mixer.allocate`, feedback rule, collective thrust, and control period |
| Simulation | Same `SimulationSpec`: `dt_physics_s`, `dt_control_s`, `dt_sensor_s`, duration; same RK4 quaternion-renormalization setting and `random_seed` from `SimulationParams` |
| Initial state | One `build_initial_state(config)` call; both arms receive the same immutable `QuadState` (`stationary_state` at the configured altitude) |
| Reference | Same immutable `AttitudeReference` object. `HOVER` holds level attitude; `ATTITUDE_STEP` holds the existing fixed +10° roll reference. No trajectory tracking or outer loop |
| Estimator initialization | ESTIMATED only: construct the initial held `PlantInput` from the shared initial rotor state, then purely evaluate acceleration at `x_0,t_0` for its first noiseless IMU sample. IDEAL has no estimator. This is part of the source treatment and must not advance plant, actuator, or clock |

The current [simulation parameters](../../configs/simulation_params.yaml) provide
the numerical values; this protocol does not retune or replace them. The first
stage is deterministic, noiseless, bias-free, disturbance-free, and restricted to
attitude and body-rate feedback. All other settings are configuration inputs, not
extra experimental variables.

## 🧾 Future data logging contract

The declarative [PairedLogSchema](../../experiments/simulation/paired_protocol.py)
freezes required field names. It does not implement logging or create a result.

| Record, cadence | Required fields | Meaning |
| --- | --- | --- |
| Pair metadata, once per arm | `experiment_id`, `source`, `config_hash`, `code_revision`, `code_tree_sha256`, `worktree_dirty` | The revision is verified against Git HEAD; the Python source fingerprint includes untracked runtime files and is rechecked between arms and after execution. A dirty worktree is explicitly marked, not silently reported as a clean commit |
| Observation consumed at each control event | `source`, `timestamp`, `sample_index`, `attitude`, `angular_velocity`, `observation_age` | `timestamp` is sensor simulation time; `sample_index` is the exact physics step of that sample; `observation_age = t_control - timestamp` in seconds. Attitude is body-to-world quaternion; angular velocity is Body FLU rad/s |
| Control event | `control_step_index`, `controller_output`, `mixer_output`, `actuator_command` | Preserve the actual controller result, allocation outcome including saturation/failure, and command passed to the plant |
| Committed physics state | `state_index`, `true_attitude`, `true_angular_velocity` | Record truth only in the audit/logging side, never expose it to the estimated controller path |
| Audit, run aggregate and event trail | `invalid_observation_count`, `rejected_observation_count`, `fallback_count`, `source_transition` | Count invalid samples and rejected consumptions separately; record each source change after the first consumed observation |

For IDEAL, the current observation object's `sample_index` is `None`; a future
logger must record the scheduler's sensor-event step index already held in its
`ObservationTrace`, without rounding a timestamp. For ESTIMATED, use the integer
`ControllerObservation.sample_index`. Both must satisfy
`timestamp == sample_index * dt_physics_s` exactly. At every control event, log the
source and age of the observation *actually consumed*; a missed sensor event is
not itself a failure if a fresh sample arrives before consumption.

`fallback_count` must remain `0`. `source_transition` is `false` for the first
consumed observation and for every later event with the same source. Any transition,
wrong source, stale or invalid required field, or attempted fallback makes the run
invalid. A rejection terminates the arm; the rejection audit must remain available.
For reproducibility, each future run must also record parameter hashes, baseline
ID, code revision, seed, scenario, and the exact paired configuration identity.
On failure, the experiment-owned `PairedRunFailure` retains the failed arm, stage,
physics step, timestamp, sample index, observed source when available, and reason.
The completed IDEAL log remains accessible if ESTIMATED subsequently fails. An
unavailable event field is explicitly `None`; it must not be fabricated from a later
plant state. The Python source fingerprint does not identify installed dependency
versions, so full environment reproduction still requires a separate environment record.

## ⛔ Forbidden behavior and execution blockers

- Never switch an ESTIMATED failure to IDEAL truth or silently relabel a source.
- Never change controller/plant/actuator parameters, initial state, reference, or
  timing between arms to improve a result.
- Never generate a measurement from a future state or the current control event's
  new plant input. At `t_0`, the initial held input comes from initial rotor state.
- Never advance sensor, estimator, RNG, clock, logger, controller, actuator, or any
  discrete simulation state inside RK4 stage or extra acceleration evaluations.
- Do not add noise, bias, disturbance, motor lag, position/velocity estimation,
  EKF, outer-loop control, HIL, or hardware claims to this first protocol.

| Historical blocker before Phase 3.2 execution | Evidence at the Phase 3.1 freeze | Required decision at that time |
| --- | --- | --- |
| Run inputs are not locked at the execution call | `PairedExperimentArm` stores shared `spec`, state, and seed, but both underlying runners still expose independent `run()` arguments; IDEAL receives seed at run time | Add a guarded paired execution entry that validates the actual arguments immediately before both calls; retain standalone IDEAL behavior |
| Logs do not yet satisfy one schema | [IDEAL log](../../simulation/runner/closed_loop.py) keeps observation metadata plus control/allocation/actuator/plant traces; [ESTIMATED result](../../experiments/simulation/estimated_attitude_loop.py) keeps full observations and controls but no allocation/actuator command trace | Add experiment-owned symmetric logging without altering physics/control paths |
| IDEAL sample index is not on its observation object | IDEAL factory leaves optional `sample_index=None`; its `ObservationTrace.step_index` carries the sensor event index | Specify and test the logger's exact-index mapping before writing paired results |
| Reproducibility metadata differs | IDEAL runner accepts parameter hashes and git revision; ESTIMATED run currently records only mode, source, and seed in metadata | Supply the same parameter hashes, baseline ID, and code revision to both results |
| Failure audit is not persisted symmetrically | Neither existing result exposes all required invalid/rejected/fallback/source-transition fields after a terminated run | Decide the experiment-owned failure record before allowing comparison artifacts |

These were **protocol blockers at the Phase 3.1 freeze**, not permission
to modify the existing runners in Phase 3.1. The shared component types and
configuration values have been aligned by the new paired composition root; the
source-specific sensor and adapter internals are the treatment under study.

## ✅ Review gate

At the Phase 3.1 review gate, Phase 3.2 could start only after a reviewer accepted
this protocol and the blockers above had explicit implementation decisions. Before any formal run, tests must
prove equal actual run arguments, equal non-observation components, correct source
mapping, no fallback, full required logs, and deterministic replay of each arm.
No performance metric, plot, comparison table, or flight conclusion is created in
this freeze phase.
