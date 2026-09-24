# Phase 3.3 formal IDEAL vs ESTIMATED paired experiment protocol

_Design freeze for review. This document authorizes no formal run, trajectory export, metric calculation, or performance claim._

---

## 🎯 Objective and interpretation

The experiment examines how replacing the controller observation source changes a
finite simulated closed-loop execution when the physical model, controller,
actuator, numerical settings, initial condition, and reference are fixed. Each
scenario is one independent pair; the standalone baseline CLI is not a paired
arm. The experiment does not compare controller algorithms, rank estimator
algorithms, prove stability, validate hardware, or establish real-flight ability.

`ESTIMATED_ATTITUDE_LOOP` is the experiment mode name. Its
`ControllerObservation.source` value is `ObservationSource.ESTIMATED`; the other
arm uses `ObservationSource.IDEAL_BENCHMARK`. Both use the same
[`ControllerObservation`](../../core/contracts/observation.py) structure.

| Mode | Observation construction | Consumer input |
| --- | --- | --- |
| `IDEAL_BENCHMARK` | Committed plant truth, explicitly labelled `IDEAL_BENCHMARK` | Attitude and angular velocity through the existing observation adapter |
| `ESTIMATED_ATTITUDE_LOOP` | Committed state and previous held input → `SensorContext` → noiseless `IdealImu` → `MinimalAttitudeEstimator` → consumer adapter | Valid estimated attitude and angular velocity; position and velocity remain invalid |

```mermaid
flowchart LR
    accTitle: Paired Observation Source Boundary
    accDescr: One fixed configuration creates two observation sources; both feed the same controller and plant configuration while truth remains available only to the benchmark source and audit logger.

    paired_config[Shared paired configuration] --> ideal_truth[IDEAL truth observation]
    paired_config --> estimated_sensor[ESTIMATED sensor and estimator]
    ideal_truth --> observation[ControllerObservation]
    estimated_sensor --> observation
    observation --> controller[Controller pipeline]
    controller --> mixer[Mixer and actuator]
    mixer --> plant[Simulation plant and RK4]
    plant --> audit[Truth audit log]
```

## 🔒 Experimental variables

The only independent variable is `observation_source`. Use
[`load_paired_config`, `build_paired_experiments`, and `assert_pair_parity`](../../experiments/simulation/paired_configuration.py)
to prepare fresh arms from one `PairedExperimentConfig`; use the locked
[`PairedRunner`](../../experiments/simulation/paired_runner.py) for a future run.
Do not invoke [`run_baseline_scenario`](../../experiments/simulation/baseline.py)
as the IDEAL half of a pair, because it is a separate historical entry point.

| Layer | Fixed setting and verification |
| --- | --- |
| Simulation | One `SimulationSpec` supplies physics dt, control dt, sensor dt, and horizon to both arms; both use fixed-step RK4 with identical quaternion renormalization and one seed from `SimulationParams` |
| Plant | Both instantiate `SimulationPlant` with the same `QuadParams`, `RigidBodyDynamics`, mass, inertia, rotor geometry, motor force mapping, and exact `NoDisturbance` environment |
| Actuator and mixer | Both use `FirstOrderRotorModel` with `tau_m_s=0`, the same initial hover rotor speed, `V1ActuatorPolicy`, and `core.mixer.allocate` |
| Controller | Fresh `ControllerPipeline` instances share attitude and rate classes, gains, inertia, feedforward flags, collective thrust, allocation feedback rule, and control period |
| Initialization | Both receive the same `QuadState` and rotor initial condition. The ESTIMATED provider starts `UNINITIALIZED` and obtains its first sample from the initial held `PlantInput` and a pure acceleration evaluation at `x_0,t_0`; IDEAL has no estimator |
| Reference | Both receive the same `AttitudeReference` object. `HOVER` and `ATTITUDE_STEP` are separate, individually paired scenarios; no outer loop or trajectory tracking is introduced |

The first formal protocol is deterministic, noiseless, bias-free, disturbance-free,
and restricted to attitude and body-rate feedback. A changed configuration,
reference, or scenario creates a different pair identity. Do not tune either arm
after seeing its output.

## 🔁 Information and execution boundaries

The scheduler samples the committed `x_k` before the control event, constructs
the current plant input after control, then integrates. ESTIMATED's first sensor
context uses an initial input built solely from initial rotor state. Later contexts
use the preceding held input. A sensor cannot read the current control event's
new output, a future state, or an RK4 stage state. RK4 stage and extra acceleration
evaluations cannot advance sensor, estimator, RNG, clock, logger, controller,
actuator, or other discrete simulation state.

At every control event, validate source, timestamp, exact physics sample index,
age, and required attitude/rate fields before calling the controller. A wrong,
stale, or invalid ESTIMATED observation aborts the arm and the pair. There is no
ESTIMATED → IDEAL fallback; `fallback_count` must be `0`. The IDEAL path remains
an explicitly labelled benchmark source and retains its existing standalone
behavior.

## 🧾 Logging and provenance contract

The shared in-memory schema is [`PairedLogSchema`](../../experiments/simulation/paired_protocol.py).
The formal names below are stable read-only aliases of existing record fields
where noted; no control or logging cadence changes are introduced here.

| Layer | Required formal fields | Current representation |
| --- | --- | --- |
| Metadata | `experiment_id`, `git_revision`, `dirty_state`, `configuration_hash`, `environment_fingerprint` | `PairedMeta`; aliases map `git_revision` → `code_revision`, `dirty_state` → `worktree_dirty`, and `configuration_hash` → `config_hash`. Also retain component hashes and `code_tree_sha256` |
| Observation, each consumed control event | `source`, `timestamp`, `sample_index`, `observation_age`, `validity` | `PairedObservationRow`; also store attitude and angular velocity supplied to the consumer |
| Truth, each committed physics step | `attitude_truth`, `angular_velocity_truth` | `PairedTruthRow` aliases of `true_attitude` and `true_angular_velocity`, with `state_index` and timestamp; truth stays on the audit side |
| Control, each control event | `controller_output`, `mixer_output`, `actuator_command` | `PairedControlRow`, with control step index and timestamp |
| Audit | `fallback_count`, `rejection_count`, `failure_step`, `failure_reason` | `PairedAudit`; `rejection_count` aliases `rejected_observation_count`, `failure_step` comes from `failure_event`. Also retain invalid count and source transitions |

For successful runs, `failure_step` and `failure_reason` are explicitly `None`.
For a rejected sensor or control observation, the failure event records the arm,
stage, physics step, timestamp, sample index, and observed source when available.
An unknown event position stays `None`; it is never inferred from a later state.
Missing required records, a source transition, or any nonzero fallback count
invalidates the pair.

The [`EnvironmentFingerprint`](../../experiments/simulation/environment_fingerprint.py)
records Python version, platform, NumPy and PyYAML versions, and the SciPy version
or `None` when SciPy is absent. It has a SHA-256 identity, is shared by both
descriptors, and is rechecked before execution, between arms, and afterward.
The descriptor also records Git HEAD, source-tree SHA-256 (including untracked
runtime Python files), dirty state, parameter hashes, seed, timing, initial
state, and reference. A hash verifies identity but cannot reconstruct uncommitted
file content. [`FormalRunPreflight`](../../experiments/simulation/formal_run_preflight.py)
requires a clean worktree and every runtime Python source to be present in the
Git snapshot. The current dirty worktree fails this execution gate.

## ✅ Protocol readiness and Phase 4 gate

**Protocol Ready: YES for architecture and format review; current checkout:
blocked by the clean-source execution gate.** The fixed settings and
observation-source distinction are represented by the paired composition root.
Protocol-only tests verify the descriptor, schema, environment fingerprint,
and failure gates without running a simulation. Formal execution and artifact
publication remain a separate Phase 4 decision.

| Blocker | Required before a formal Phase 4 run |
| --- | --- |
| Dirty, partly untracked source tree | `PairedRunner.preflight_formal()` rejects it. A future execution requires a reviewed, clean source snapshot; no automatic commit or stash occurs |
| Estimator initialization | Formal preflight requires fresh `UNINITIALIZED`; the t0 IMU sample initializes it; immediately before the first control event the estimator must be `READY` with matching t0 measurement provenance |
| Result persistence | The [persistence protocol](phase3_result_persistence_protocol.md) freezes required success and failure records. A writer and atomic publication policy must be reviewed before producing formal artifacts |

After these gates are resolved and reviewed, Phase 4 may run a fixed scenario
pair and evaluate only predeclared, finite-simulation observations. This Phase
3.3 freeze produces no trajectory, metric, plot, ranking, or flight conclusion.
