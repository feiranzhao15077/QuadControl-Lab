# Correlated position/IMU initializer V2 and optional shadow V3

2026-10-31. Develop on the retained failed physical holdout; never reclassify it.
No default activation or control/certificate authority. V1 coarse initialization
and old shadow models remain available with unchanged behavior.

## Algorithm and assumptions

Initialize by V1 affine-projected position/IMU proper rotation. Retain its existing
curvature/noise rank guard. Refine with position-only generalized least squares
using the existing nine-state preintegration transition/process covariance and
Markov innovation whitening, including shared cross-time errors. Solve free
initial position, initial velocity and a world rotation increment (nine columns).
Apply a proper SO(3) left rotation, relinearize, maximum six iterations;
reject any nonfinite/rank-deficient solve, step >0.1 rad, or lack of convergence
to a rotation step <=1e-7 rad. Never use the last unconverged iterate.
Report every initialization step, coarse and final rotation, covariance choice
and explicit final-envelope origin. No heading/reference/truth enters this seed.

Gyro bias is zero only as a starting-point convention, as in V1 integration;
it is not an estimator prior, fixed final parameter or extra information.
The final existing joint GLS still estimates all three gyro biases, free
translation/velocity, primary heading offset/drift and independent reference
intercept, with unchanged covariance and final 0.02 rad / RMS 2 / 3.5 sigma gates.
Final gyro-bias corrections remain included in the local correction bound.
Known gravity and zero acceleration bias assumptions persist.

Exploration of position-only rotation PLUS free gyro-bias initialization moved
two retained records outside the final envelope; it is retained as an unsuccessful
prototype. The chosen nine-column seed follows the same starting-point convention
as V1 while accounting for correlated random error. This is a changed nonlinear
initialization center, not proof that the old linear envelope was satisfied.
No heading-based centering, previous-window warm start or hidden prior.

Reference: [GTSAM preintegration documentation](https://borglab.github.io/gtsam/preintegratedimumeasurements/)
and [Forster et al., on-manifold preintegration](https://arxiv.org/abs/1512.02363)
motivate explicit covariance handling; this project retains its own midpoint
propagation/Markov factorization and adds no GTSAM dependency.

## Retained development regression

`heading_position_gls_development_v1.json` freezes input hashes and expectations.
Recompute all 20 recorded window outcomes in the failed campaign, reproduce V1
statuses/corrections, and require correct new nominal/drift availability or hover
refusal. Add five variants of each of four nominal window-20 records: primary
drift, reference drift, common drift (0.00015 rad/s), gyro bias
[5e-5,-4e-5,8e-5] rad/s and alternating +/-0.15 m inconsistent x positions.
Require respective disagreement/disagreement/no-change/no-change/refusal.
Forty calculations; no physical reruns. Inputs and code archive retained; no claim
of fresh evidence or a new safety probability. Earlier exploratory fits and the
float-timestamp loader correction remain documented as development activity.

## Separate fresh physical acceptance

Only after development passes, freeze `heading_position_gls_physical_v1.json`
with new map geometry, starts/heights and sensor seed triples not used in
development. Exactly 20 formal-plant attempts, one each, three workers; eight
baseline/monitored nominal/drift pairs, two additional reference-fault monitors
and one hover pair. Use the established 26.6 s, 0.35 m reference (hover distance 0).
All original physical/covariance/source and bounded-worker/log gates remain.
All 11 full main-file pairs must be byte-identical; explicitly audit new model,
convergence, sensor-only inputs, final center and unchanged final limits.
Faults still latch at 22.000 / 22.055 s; no resurrection. Weak hover stays
unavailable. Every required usable window must actually be available.
All finite sidecar callbacks <=5 ms required separately from functionality.
No retry, omission or post-outcome threshold changes; preserve every failure.
OPENBLAS_NUM_THREADS, OMP_NUM_THREADS, MKL_NUM_THREADS = 1.

These are local airborne calibration regressions in complete known maps,
not forest traversal, unknown-map perception, takeoff/landing, real flight,
full-loop timing or hard real time. Common drift remains a blind spot.
