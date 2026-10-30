# Position/IMU attitude seed development protocol v1

Declared 2026-10-30 before the complete archived-window campaign. Three development
probes (window starts 5, 95, 515 seconds) were already inspected; no holdout claim.

The retained stress record had 104 fresh normal-worker returns: three usable and
101 OUTSIDE_LOCAL_ENVELOPE. Use every one of those windows, not selected successes.
Freeze the original manifest, canonical raw packets, reference and result logs by
hash. No new physics and no repeat of the failed ten-minute timing experiment.

Add opt-in monitor ALARM_ONLY_HEADING_SHADOW_POSITION_SEED_V2, retaining the legacy
default. Preintegration and full shared IMU/heading covariance remain unchanged.
For each existing aiding epoch, let d(t) be IMU displacement in the initial body
frame and y(t)=p(t)+g_up*t^2/2. The measurement equation is
y(t)=p0+v0*t+R0*d(t). Project out [1,t] from both matrices; solve their proper
rotation alignment by a 3x3 SVD, enforcing determinant +1.

Seed guards: at least four finite actual aids, strictly increasing rebased time;
second body singular value >1e-6 of the first; second world singular value
>3.5*position_std*sqrt(aid_count). The latter is an excitation heuristic, not a
confidence interval under correlated IMU error. Rank-deficient or weak position
curvature returns unavailable, without a stationary/truth/filter fallback.

The seed uses no primary/reference heading, truth, known initial velocity,
stationary prior or past-window state. It supplies only the starting rotation;
initial p/v/attitude, heading intercept and three gyro biases remain nuisance
variables in the existing final fit. Reused observations are not appended as new
measurements and no seed covariance/information is added.

The new final local envelope is centered at this explicit position/IMU seed,
not at the legacy first-accelerometer seed. This is a model-version change, not
an assertion that the two envelopes are identical. Keep the numeric 0.02-rad
attitude-plus-normalized-gyro limit, residual RMS<=2 and 3.5-sigma drift rule.
No iterative resetting of the origin or bypass of these final guards.

Targets for this used-data development regression:

- Recompute all 104 legacy fits with exact statuses and numerical agreement
  (rtol1e-9/atol1e-10) to the original archived results.
- All 104 candidate nominal fits must be NO_DRIFT_EVIDENCE_IN_THIS_RECORD, with
  unchanged final gates and initialization diagnostics retained.
- At ends 25,120,300,535 seconds, separately inject primary drift, reference drift,
  common drift at 0.00015 rad/s; three-axis gyro bias [5e-5,-5e-5,1e-4] rad/s;
  and alternating +/-0.5m position inconsistency. Primary/reference drift must
  report relative change, common drift and gyro-only must not become primary
  drift evidence, and inconsistent positions must refuse. All 20 variants remain
  explicit counterfactual sensor tests, not new physical flights.
- Independent geometry tests recover full rotations and reject degeneracy;
  malformed data, a real owned worker and source-first refusal are checked.

Freeze source/config/tests/this protocol before all 124 comparisons, retain every
outcome, and do not alter targets after results. No runtime activation in existing
flight defaults. No new latency, long-duration, detection-generalization or
physical-control claim, and no change to any historical campaign outcome.

The position/velocity/gravity split follows the preintegration relation described
in the primary [GTSAM documentation](https://borglab.github.io/gtsam/preintegratedimumeasurements/).
The projection/alignment initializer here is a local implementation, not adoption
of GTSAM or proof of its guarantees. Final uncertainty remains first-order local;
data-dependent initialization does not establish global calibration or exact
nonlinear confidence coverage.
