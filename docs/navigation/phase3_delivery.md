# Phase 3 aided estimated navigation delivery

G3 passed on 2026-10-19 under the frozen v2 ideal simulated sensor protocol.
The formal plant completes all four Phase 2 missions using complete ESTIMATED
observations for control. Python remains the sole owner of physics and time;
Unity displays recorded committed physical states. Historical MinimalAttitudeEstimator,
scientific results and controller gains are unchanged.

The new AidedInertialEstimator maintains position, velocity, quaternion and a
9-dimensional local error covariance. A sensor bridge emits 200 Hz IMU packets
and 20 Hz position/yaw fixes. IMU delta-angle and delta-specific-velocity accumulate
the existing RK4 stages without modifying their returned derivatives or integrating
a second plant. The estimator receives immutable sensor contracts without true
velocity or full true attitude. Only the sensor bridge and independent audit read
truth. The consumer gate rejects wrong source, invalid fields, stale data and wrong
sample indices before control. Every accepted controller observation is ESTIMATED;
there is no implicit truth fallback.

Stationary IMU alignment and an explicit zero-velocity prior initialize the filter.
During flight, specific force drives translation rather than being treated as the
gravity direction. Position and heading innovations have frozen rejection gates;
covariance uses Joseph updates, local attitude resets and PSD checks. Estimated
landing decisions use estimated feet on the known ground plane, low-speed dwell
and a modeled motor-decay wait. Actual rotor stop and ground contact are independently
audited. The formulation references [Solà's ESKF paper](https://arxiv.org/abs/1711.02508)
and [PX4's navigation-filter documentation](https://docs.px4.io/v1.16/en/advanced_config/tuning_the_ecl_ekf);
no external implementation was copied or installed.

| Frozen scenario | Tracking RMS (m) | Maximum tracking error (m) | Arrival hold maximum error (m) | Result |
| --- | ---: | ---: | ---: | --- |
| Offset hover | 0.050707 | 0.150000 | 0.000090 | PASS |
| Vertical takeoff / landing | 0.008050 | 0.027393 | 0.000181 | PASS |
| Diagonal waypoint | 0.013989 | 0.024004 | 0.008492 | PASS |
| Takeoff / three horizontal legs / landing | 0.015297 | 0.028932 | 0.009685 | PASS |

Across these cases, maximum estimated position error is 1.42349e-5 m, velocity
error 3.67600e-6 m/s and attitude error 2.41484e-6 degrees. These small values belong
to ideal, noise-free measurements with known zero biases and truth-derived aiding.
They are not expected real sensor accuracy. Estimation error is audited at 200 Hz;
flight metrics use committed 1 kHz states. Maximum speed is 0.259872 m/s, airborne
acceleration 0.487943 m/s² and tilt 0.349481 degrees. Both landing cases finish with
all four pads in contact and rotor speeds below the frozen 1 rad/s limit. No nominal
allocation failure, continuous saturation, invalid acceptance or truth fallback occurs.

Five separate fault cases inject position dropout, stale IMU timestamps, wrong
observation source, invalid fields and a 1 m position outlier at t=2 s. All terminate
before the next control/plant commit after rejection. Dropout rejects at 2.105 s;
the other faults reject at 2.000 s. Their individual manifests correctly report
FAILED, while the diagnostic reports PASS for the expected rejection behavior.
There is no automatic reset or measurement substitution.

Two independent 2000-step estimated runs are bit-identical, with state SHA-256
31c0109764b26f99ccf81f424bf2417e215fb06e7d5eb2d4c48a361985d833c4.
The short Phase 2 truth regression preserves its earlier state SHA-256
fe7fcc1ed47104351288b7b147fd21634d793701eeb4f414ef04d8e979bdee06.
Fifteen targeted filter and IMU-quadrature tests passed, including numerical
Jacobians, covariance, rejection gates and unchanged RK4 state bytes. Frozen
scientific experiments and the full-project suite were not rerun.

An independent analytic specific-force diagnostic uses sustained 0.8 m/s²
horizontal acceleration. The unchanged legacy estimator develops 4.66371 degrees
of tilt bias; the aided filter records zero error within floating-point resolution
for this ideal profile. This diagnostic is outside the flight envelope and does
not establish zero error for arbitrary motion.

The first protocol version and all failures are retained. Its instantaneous-IMU
trapezoid missed within-interval actuator/contact changes, causing a 0.506100 m/s²
takeoff acceleration against the 0.5 m/s² gate. Its 0.5 mm compression landing
predicate also prevented shutdown when powered thrust supported nearly the entire
weight. Version 2 corrects interval measurement integration and uses the physical
zero-height foot/ground boundary. Acceptance limits, controller/filter gains,
covariance settings and sensor rates remain unchanged. The corrected vertical
case was retained and combined with the other three v2 cases without rerunning it.

Actual Unity 6000.3.15f1 Play Mode passed 501 bundled Transform fixtures and
779 estimated-navigation replay observations. Source hash, feedback source, mission
state and reference coordinates also match the CSV. Maximum position, attitude
and time differences are 3.65115e-6 m, 1.63480e-8 rad and 3.55271e-15 s.
Acknowledged play/pause/reset, cleared trails, stale pose hold and disconnect
behavior passed without runtime errors. The screenshot was inspected: it labels
estimated feedback, physical body truth and simulated aiding. Evidence is in
results/autonomy/unity-acceptance-dd00178cf5d245a089d62d049c5af36f.
The initial post-run Python comparison had a new reference-column spelling error.
After correcting it, comparison of the same preserved Unity samples passed;
comparison-repair.json records the repair. Unity and plant runs were not repeated.

Evidence under E:\deepseekworks\QuadControl-Lab-v2-autonomy:

- results/autonomy/phase3_acceptance.json: consolidated report and Unity evidence.
- results/autonomy/phase3/suite-d615d9c20b834dc384bc64b2f08246aa.json: four successful v2 cases.
- results/autonomy/phase3/validation-4541512ba635496b89de92629b2b55cf/manifest.json: diagnostics and repeatability.
- results/autonomy/phase3/suite-5db27fe0d0654c67b87aa23c1a381713.json: retained v1 failures.
- configs/autonomy/phase3_estimated_navigation_v1.json: preserved initial protocol.

Run from PowerShell at the independent worktree:

```powershell
.\.venv\Scripts\python.exe -m navigation --estimated --suite
.\.venv\Scripts\python.exe -m navigation --estimated --scenario hover_offset
.\.venv\Scripts\python.exe -m tools.accept_estimated_navigation
```

Each invocation creates new run identities. To view the completed 88.4 s mission:

```powershell
.\tools\run_viewer.ps1 -Source 'E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase3\estimated-nav-bce74785d23c4a0ca82d6b9615a55f13\trajectory.csv' -Duration 88.4
```

Open E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer in Unity
6000.3.15f1, open Assets/Scenes/Viewer.unity and enter Play Mode. Select Connect
Python on port 5057, then Play. Body is labeled PLANT_TRUTH and controller feedback
ESTIMATED. This is replay of a completed physical closed-loop run. Automated
display acceptance is reproduced with tools.accept_viewer --source and the same CSV.

Limits remain ideal simulated position/yaw aiding, known zero IMU bias, stationary
initialization, a known ground plane and small low-speed missions. Noise, bias
estimation, delayed aiding, coning/sculling robustness and independent localization
need later protocols. Static obstacle planning, partial observation and broader
mission/failure coverage remain later gates. No real-flight guarantee is claimed.
No commit or push was performed.
