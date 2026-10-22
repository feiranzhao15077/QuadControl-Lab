# Phase 3 aided inertial navigation protocol

Version 2 frozen before its experiments, 2026-10-19. The executable protocol is
`configs/autonomy/phase3_estimated_navigation.json`, which pins the Phase 2 protocol
hash and reuses its four scenarios, controls, formal plant, contact model and flight
gates. No historical estimator or frozen result is changed.

The filter uses local quaternion error, nominal position/velocity/quaternion and
a 9-dimensional error covariance. The formulation is informed by
[Solà's ESKF reference, sections 5–6](https://arxiv.org/abs/1711.02508).
Position and heading aiding are separate measurements, following the sensor-fusion
separation described in the [PX4 navigation-filter documentation](https://docs.px4.io/v1.16/en/advanced_config/tuning_the_ecl_ekf).
No PX4 implementation is copied or installed.

The implemented scope is ideal simulated IMU at 200 Hz plus ideal position and yaw
fixes at 20 Hz, with known zero IMU biases. Filter covariance/noise-density values
are explicit fusion design assumptions even though simulated measurement noise is
zero. This is neither unaided inertial navigation nor independent real localization.
Position/yaw fixes are deliberately truth-derived simulated sensor measurements.
They carry that provenance and do not contain true velocity or full true attitude.

Version 1 is preserved in phase3_estimated_navigation_v1.json and the failed
suite-5db27fe0d0654c67b87aa23c1a381713.json. Hover and waypoint-only cases passed;
both takeoff/landing cases failed the acceleration and motor-stop gates. Its
instantaneous-IMU trapezoid did not resolve actuator/contact changes inside a sensor
interval. Its 0.5 mm compression predicate also assumed substantial ground loading
while the powered vehicle still carried nearly its own weight.

Version 2 fixes the measurement implementation using interval delta-angle and
delta-specific-velocity accumulated from the existing four RK4 derivative stages.
The wrapper returns each original derivative unchanged. Only at a committed sensor
boundary are accumulated IMU deltas emitted, with their exact interval and last
physics index. It neither advances a second plant state nor exposes stage states to
the estimator/controller. The frozen historical instantaneous-IMU path is unchanged.
Midpoint orientation transforms the body-frame IMU integrals; high-rate coning and
sculling robustness are outside this low-rate/low-tilt protocol.

The touchdown geometry is corrected to nonpositive estimated foot height on the
known ground plane, with the existing low-speed dwell and modeled motor-decay wait.
It requires no arbitrary spring compression while motors remain powered. The
physical ground-plane boundary is zero by definition. Every flight/estimation
acceptance limit, controller gain, filter gain/covariance and sensor rate is unchanged.

Initialization requires an explicit stationary setup prior, simultaneous position/yaw
fixes, gravity-dominated specific force and low gyro rate. Initial velocity is the
declared zero-velocity prior. Roll/pitch derive from stationary IMU alignment, never
plant attitude. Norm tests alone do not prove stationarity; the prior is part of the
frozen initial-condition protocol. After initialization, accelerometer specific force
drives inertial translation, not a gravity-direction correction during flight.

The sensor bridge validates scheduler committed-state and preceding-held-input
indices before evaluating acceleration through the existing formal plant. A new
bridge admits the audited stateless contact environment; the historical
PlantAccelerationProvider's exact-NoDisturbance restriction remains unchanged.
Only the bridge can read truth to generate measurements. The estimator receives
sensor-only immutable contracts; the controller consumes complete ESTIMATED
observations, checked for source, validity, timestamp and sample index.
Estimated-mode touchdown decisions use estimated pose and velocity on the known
ground plane, with a modeled motor spin-down wait. Actual ground contact and rotor
stop are checked only by the independent acceptance audit.

The frozen maximum estimation errors are 0.05 m position, 0.05 m/s velocity, 1°
attitude and 0.02 rad/s angular velocity; RMS limits are 0.02 m, 0.02 m/s and 0.30°.
Quaternion normalization error must be <=1e-12 and covariance eigenvalues >=-1e-10.
All nominal accepted controller observations must be ESTIMATED with zero truth
fallbacks or invalid acceptances. Phase 2 flight thresholds remain unchanged.

At t=2 s in separate short offset-hover cases, inject position dropout, stale IMU,
wrong observation source, invalid fields and a 1 m position-fix outlier. Reject before
the next control/plant step, retain context, and terminate the experiment by t=2.16 s.
No controller-gain change, observation substitution, automatic reset or truth fallback
may repair these cases.

A separate synthetic specific-force diagnostic uses 0.8 m/s² sustained horizontal
acceleration for six seconds. It must reproduce >=3° legacy tilt bias while the new
measurement-aided filter stays below 0.5°. This diagnostic is outside the flight
envelope and is not a navigation task or regeneration of historical experiments.
Preserve every nominal and diagnostic failure. Noise, bias estimation, delayed aids,
uncertain ground and broad operating-envelope claims require later protocols.
