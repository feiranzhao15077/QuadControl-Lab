# Phase 0 source and environment audit

_Read-only findings and approved engineering decisions, 2026-10-19._

---

The original source checkout remains at `64bb6f1bd7dd0103bc03a1317dbd8d4a286bd8b1`,
with three modified and seven untracked documents. The visual/result checkout and
GitHub main are at `123ab8a57f355e7c615a9c841fcd94b84b5ddd91`.
The scientific result freeze is `427ed6a0ef3c45805b565f09369c2deb34888c7c`.

The approved worktree starts from 123ab8a and inherits the later mechanism evidence.
There are no core/controller/estimator/simulation changes between 64bb6f1 and that
base. Original user documents were not copied over, stashed, deleted or edited.

| Area | Implemented | Important limit |
| --- | --- | --- |
| Plant | SimulationPlant, motor mapping, rigid-body dynamics, RK4 | No ground contact or obstacle collision model |
| Timing | SimulationClock, sensor/control scheduling, held plant input | Historical public runner was batch-only |
| Control | Attitude/rate pipeline; PositionController and AltitudeController | Formal fixed-attitude runner has no navigation outer loop |
| Outer-loop verification | Separate closed-loop harness and tests | Verification-only integrator and quasi-static motor assumptions |
| Observation | Consumer field validity, provenance and freshness gate | Full-state estimated position/velocity unavailable |
| Attitude estimation | Gyro propagation and specific-force gravity correction | Frozen dynamic assumption mismatch; cannot be treated as navigation-ready |
| Evidence | Paired formal plant, Layer A/B, Figure 1-5 | Paired JSON has no position trace |
| Navigation | No complete planner, mapper or autonomous mission manager | Must be new development with independent identities |

The historical paired manifest and both arm files were checked against the frozen
SHA-256 catalog during the review. Full-pose replay uses the baseline CSV fields;
paired replay uses `attitude_truth`, not the consumed estimated observation.

Unity 6000.3.15f1 is installed at `E:\Unity\Editor\6000.3.15f1\Editor`. The separate
`E:\无人机unity` repository is a scene/art prototype with direct Transform movement,
user changes and an automatic push hook. It is not used as a physics backend.

Python 3.11.9 is selected explicitly. The default `python` command instead points
to Conda Python 3.14.7. A local .venv and requirements-autonomy.lock.txt isolate the
new runtime. Package discovery now includes estimation and visualization, fixing the
previous omission of estimation from installed distributions. No PyBullet, ROS, PX4,
Gazebo or Unity package was installed for Phase 1.

| Reference | Pinned commit | License | Intended use |
| --- | --- | --- | --- |
| PX4 | [9ad4216](https://github.com/PX4/PX4-Autopilot/tree/9ad42167e0943715fc0b27cec8e06a74aa73ba44) | BSD-3-Clause | Control/estimation/failsafe architecture; optional EKF2 evaluation |
| RPG | [22b55b0](https://github.com/uzh-rpg/rpg_quadrotor_control/tree/22b55b085546a3322c302a68c2b67108a092a298) | MIT | Reference interfaces, feedforward and mission watchdog |
| Fast-Planner | [41be219](https://github.com/HKUST-Aerial-Robotics/Fast-Planner/tree/41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd) | GPL-3.0 | Mapping, inflation and trajectory feasibility reference |
| EGO-Planner | [bfda512](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5) | GPL-3.0 | Planner architecture reference |
| EGO-Swarm | [92fe9f7](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/92fe9f7227b2da819133eb8e0e8c7fc000f6ae20) | GPL-3.0 | Optional planning component; exclude fake_drone |
| EGO ROS 2 | [23a8d5a](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/23a8d5a191711dd65633df689bd00f55d4dea8f9) | GPL-3.0 | Optional isolated Humble/CycloneDDS adapter evaluation |
| gym-pybullet-drones | [f83fbdd](https://github.com/learnsyslab/gym-pybullet-drones/tree/f83fbdd4ee1c07e1afa52694963f3a9a889a0f56) | MIT | Multi-rate experiment/logging reference; no second physics engine |

No third-party implementation was copied into this increment. EGO's default direct
command-to-odometry simulation does not satisfy this project's flight requirement.
Future GPL component reuse requires an explicit project-license/integration decision.

The estimator route remains: preserve MinimalAttitudeEstimator; diagnose dynamic
correction separately; add simulated IMU plus position/heading aiding; validate an
independent navigation estimator; only then enable the estimated-navigation arm.
