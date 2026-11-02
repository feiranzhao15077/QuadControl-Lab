# QuadControl Lab

*A modular, deterministic quadrotor flight-control simulation and architecture study.*

This branch now develops a sensor-driven autonomous-flight simulator alongside
the frozen control-study baseline. The current product direction is an interactive
Python/Unity flight laboratory: live mission execution, explicit task admission,
then bounded disturbance robustness. See the
[current direction](docs/navigation/development_direction.md).

The live Viewer now accepts 1–4 ordered waypoints before first Play, with explicit
sanity rejection, a new paused run on application, and server-enforced locking
after start. One actual Editor out-and-back flight completed both goals and
landing. See [task controls and acceptance scope](docs/navigation/operator_task_delivery.md).

An opt-in Python collinear rolling experiment now preserves the .15 m/s reference
limit while reducing same-scene mission simulation time by 21.22% against the
historical baseline. Full landing and a post-splice fault stop passed; this
experimental planner has not replaced the default live Viewer. See
[continuous-splice evidence and limits](docs/navigation/rolling_forest_delivery.md).

Expanded rolling coverage and an actual live Unity check now pass. Launch the
preset-only experimental mode with `tools/run_live_mission_viewer.ps1 -RollingStraight`;
the panel shows live splice progress and the camera can follow the aircraft.
See [operation and validation](docs/navigation/rolling_viewer_delivery.md).

A separate curved-reference experiment now certifies the full reference and every
standard braking trajectory along it. One L2 flight completed four moving corner
splices and landing; a mid-curve stale-depth trial verified the family-certified
stop. This Python experiment is outside the live Viewer options. See
[curve proof and flight scope](docs/navigation/curve_certificate_delivery.md).

The first optional compute optimization preserves complete flight records while
reducing observed same-task wall time by about 32% on this machine. Enable it with
`tools/run_live_mission_viewer.ps1 -ScreenedClearance`; see the
[performance evidence and limits](docs/navigation/flight_performance_delivery.md).

Autonomy/Unity development is on this experimental branch. See the
[navigation overview](docs/navigation/README.md) and
[GitHub delivery notes](docs/navigation/github_delivery.md) for source, reproducibility
and current acceptance limits. Covariance matching v1 exposed flight failures;
the subsequent explicit bounded-rejection mode passed seven full-flight regressions
and safely refused five precision-ineligible starts. See the
[guarded covariance delivery](docs/navigation/guarded_covariance_delivery.md).
The earlier ideal-model and smooth-startup results retain their original scope.

Actual Editor replay checks and complete videos for the latest guarded flight and
the separate ideal-sensor forest baseline are recorded in the
[Unity replay delivery](docs/navigation/guarded_unity_delivery.md).

The subsequent L1 forest/noise joint regression passed three fixed medium-noise
seeds plus an exact repeat, 112 tests, and an actual complete Unity replay/video.
See [the joint forest delivery](docs/navigation/guarded_forest_delivery.md).

The L2 denser forest/noise joint regression also passed all four flights, 119 tests,
independent audits and an actual Unity full-mission replay/video. See
[the L2 delivery](docs/navigation/guarded_forest_l2_delivery.md).

The sequential L2 speed experiment passed both .18 and .20 m/s tiers with unchanged
safety gates, eight complete flights, 124 tests and actual Unity replay/video. See
[the speed experiment delivery](docs/navigation/guarded_forest_speed_delivery.md).

Position transport characterization passed four short-loss complete flights and
two expected estimator-refusal evidence cases, with 134 tests and actual Unity
replay/video. That characterization retains the strict estimator; bounded delayed fusion is documented below. Safe landing after position loss remains unsupported.
See [the transport delivery](docs/navigation/position_transport_delivery.md).

---

## 📋 Overview

QuadControl is a modular quadrotor flight-control simulation framework with deterministic experiment infrastructure and observation-estimation-control pipeline.

The repository is designed for auditable research work: physics ownership, simulation timing, actuator state, sensor measurements, observation provenance, and controller boundaries are explicit. The project is not presented as a complete production flight stack.

## 🎯 Long-term goal

Build a maintainable four-rotor control laboratory that can support:

- rigid-body and actuator simulation;
- deterministic controller and estimator experiments;
- reproducible validation artifacts;
- clear separation between truth, measurement, estimation, and control;
- future extensions such as full-state estimation and position control through separately reviewed phases.

## 🏗️ Frozen control-study architecture

```mermaid
flowchart TB
    accTitle: QuadControl Lab observation and plant architecture
    accDescr: The benchmark path wraps committed truth, while the estimated path converts IMU measurements into a partial attitude observation. Both paths reach the unchanged controller pipeline and share the mixer, actuator, motor, dynamics, and integration plant path.

    truth_state["Committed QuadState truth"]
    ideal_provider["IDEAL_BENCHMARK provider"]
    imu["IdealImu"]
    measurement["ImuMeasurement"]
    estimator["MinimalAttitudeEstimator"]
    estimated_provider["ESTIMATED provider"]
    observation["ControllerObservation"]
    adapter["ConsumerObservationAdapter"]
    controller["ControllerPipeline"]
    mixer["Mixer"]
    actuator["ActuatorPolicy"]
    motor["Rotor state + core.motor"]
    dynamics["core.dynamics"]
    integrator["RK4 integrator"]

    truth_state --> ideal_provider --> observation
    truth_state --> imu --> measurement --> estimator --> estimated_provider --> observation
    observation --> adapter --> controller --> mixer --> actuator --> motor --> dynamics --> integrator --> truth_state
```

The two observation paths are explicit and mutually selected:

- `IDEAL_BENCHMARK`: committed truth → benchmark observation → consumer adapter.
- `ESTIMATED`: `IdealImu` → `ImuMeasurement` → `MinimalAttitudeEstimator` → estimated observation → consumer adapter.

`ESTIMATED` in this historical attitude loop supports an attitude/rate inner-loop consumer only. It does not provide valid position or velocity. The autonomy branch uses a separate navigation estimator; see the navigation overview above.

## ✅ Current autonomy branch capabilities

- Python owns the formal plant and fixed-step simulation clock; Unity displays committed poses.
- Simulated IMU, local position and heading aiding feed a separate navigation estimator.
- Observed-map planning, static/forest obstacle avoidance and complete takeoff/landing missions.
- Explicit estimator rejection, bounded delayed position fusion and optional simulated backup landing.
- Optional heading monitoring and fresh-record rebuilding, with no flight-control authority.
- Recorded flight/monitor replay and a live guarded L2 forest mission entry point.
- Auditable source snapshots, deterministic comparisons and retained failed experiments.

These capabilities have distinct assumptions and acceptance limits; consult the
[navigation evidence index](docs/navigation/README.md). They are not one combined
hardware-ready or continuously available flight stack.

The following capabilities describe the frozen attitude-control study:

- Four-rotor rigid-body dynamics simulation.
- Fixed-step simulation clock and RK4 integration.
- First-order rotor state model and rotor-to-force mapping.
- IMU measurement model with explicit specific-force semantics.
- Immutable observation and actuator contracts with provenance.
- Minimal attitude estimator using gyro propagation and gravity-direction correction.
- Deterministic IDEAL benchmark experiments.
- ESTIMATED attitude inner-loop observation and controller-boundary validation.

## 🚧 Frozen attitude-study limits

The original attitude-only baseline does not implement:

- EKF or full-state estimation;
- position or velocity estimator;
- GPS, magnetometer, barometer, or sensor fusion;
- position hold or altitude hold from estimated position/velocity;
- a production sensor latency/dropout model;
- a real-flight safety or stability guarantee.

The `QuadState` carried by a partial estimated observation is a structural carrier. Invalid fields are not truth, zero-filled estimates, or benchmark fallback values. Later autonomy development uses a separate explicit navigation-estimation path; the frozen attitude estimator remains unchanged.

## 🧪 Validation

Existing evidence is indexed in [`docs/project/validation_summary.md`](docs/project/validation_summary.md):

- Hover baseline.
- Attitude step.
- Deterministic initial perturbation.
- Deterministic disturbance torque.
- Estimated attitude inner-loop.

The first four families have persisted artifacts under [`results/`](results/). The estimated attitude inner-loop has implementation and regression-test evidence; it is intentionally not described as a full-plant estimated flight experiment.

## 🔧 Quick start

Create or activate a Python 3.11 environment, install the project dependencies, and run the verification suite:

```powershell
python -m pip install -r requirements.txt
pytest -q
ruff check .
mypy core controllers tests simulation estimation experiments
```

The repository's formal parameter/configuration paths are injected and validated by the existing phase contracts. Do not modify gains or YAML files when reproducing a recorded experiment.

## 📚 Project records

- [`docs/project/quadcontrol_final_status.md`](docs/project/quadcontrol_final_status.md) — final capability and limitation statement.
- [`docs/project/quadcontrol_architecture.md`](docs/project/quadcontrol_architecture.md) — layer ownership, dependency rules, and data flow.
- [`docs/project/validation_summary.md`](docs/project/validation_summary.md) — existing experiment artifact index.
- [`docs/simulation/phase6_status.md`](docs/simulation/phase6_status.md) — chronological Phase 6 status.
- [`docs/architecture.md`](docs/architecture.md) — historical architecture decisions.
- [`docs/reference_projects/`](docs/reference_projects/) — open-source architecture study notes.

## 📁 Repository structure

```text
core/          Shared state, physics, allocation, parameters, and contracts
controllers/   Attitude/rate control pipeline
simulation/    Clock, integrator, motors, sensors, scheduler, and plant assembly
estimation/    Measurement-to-observation contracts and minimal estimator
experiments/   Reproducible experiment composition and metrics
results/       Committed experiment artifacts
tests/         Unit, physics, architecture, and regression checks
docs/          Architecture decisions, phase records, and final project documentation
```

## 📄 License

No license has been selected yet. The repository is currently an engineering/research workspace; a formal license decision remains a project-owner responsibility.

Bounded delayed-position fusion now completes 20ms delayed-fix L2 flights for
three fixed seeds and an exact repeat. Zero delay retains the complete legacy
state digest; out-of-window fixes and long loss still refuse.
See [the delayed-fusion delivery](docs/navigation/delayed_position_delivery.md).

An opt-in simulated backup-position path now supports a certified stop and short
hover after a primary position timeout; both-source failures still refuse further
simulation. See [the recovery delivery](docs/navigation/position_recovery_delivery.md).

The subsequent opt-in simulated recovery can certify a fresh observed descent
corridor, land and stop the motors with a healthy backup position source. The
original mission remains failed; see [the landing delivery](docs/navigation/recovery_landing_delivery.md).

New-forest emergency-landing holdout validation **did not pass**: one verified
landing, two stop-admission refusals (including a repeat), two secondary-fault
exceptions and two invalid off-lattice scene inputs. All raw attempts were retained;
post-campaign preflight/audit corrections did not rerun or replace physical trials.
See [the independent validation report](docs/navigation/recovery_holdout_delivery.md).

The subsequent opt-in recovery revision resolves endpoint stopping, a coarse
planning corner false positive and backup switching during an existing recovery.
Corrected development regression verified nine simulated landings and three
expected refusals. Thirteen attempts include one retained misconfigured descent
fixture that refused takeoff; the original campaign remains FAILED and its
single-case supplement is archived separately. Unity replay/video passed.
See [the correction delivery](docs/navigation/recovery_revision_delivery.md).

The subsequent frozen held-out recovery acceptance passed all eleven cases across
three unseen layouts and new fault combinations: nine simulated landings (including
an exact repeat) and two expected refusals, with the published physical model
unchanged. Eighty related tests passed. Actual Unity replay/video passed after one
same-source retry for an external Unity Connect TLS error; the failed rendering
attempt is retained. All original fault missions remain FAILED. See
[the independent recovery delivery](docs/navigation/recovery_independent_delivery.md).

Opt-in heading measurement noise/fixed-bias development passed nine evidence
cases: eight simulated landings and one common-heading innovation refusal.
Zero heading error retained the complete legacy physical digest; the new biased
repeat also matched exactly. Filter/controller/covariance/NIS gates stayed fixed.
Small declared biases were tolerated but not estimated or removed. Actual Unity
replay and complete video passed. See
[the heading-error delivery](docs/navigation/heading_development_delivery.md).
