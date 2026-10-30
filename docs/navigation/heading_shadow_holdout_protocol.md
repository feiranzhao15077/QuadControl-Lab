# Fresh synthetic input holdout v1

Declared 2026-10-30 before generating or scoring any configured held-out record.
Production navigation, detector, source/age guards, covariance and gates are frozen.
Generator tests use a separate neutral motion and seed 7, never these candidate fits.

Scope: independent-from-development analytical sensor inputs, not an independent
quadrotor plant, real-world dataset, forest flight or new timing endurance run.
Three new multisine motion families cover 3D translation, changing roll/pitch,
forward/reverse yaw turns and yaw wrapping. Cross them with three new IMU/aid
noise seeds; reference seeds are distinct. Noise realizations are deliberately
paired across families and fault variants, not nine independent random trials.
Three further seeds use affine translation and constant orientation as weak
excitation controls. New seeds are checked against the pre-existing config tree.

The analytical generator does not call filter/plant propagation. Position,
velocity and acceleration are closed-form multisine derivatives. Rotation is
Rz(yaw)Ry(pitch)Rx(roll); body angular velocity is derived from Euler rates.
An independent finite-difference R^T*dR/dt test checks the body-rate formula.
Midpoint body specific force is R_mid^T*(a_mid+g_up); interval deltas multiply
midpoint force/rate by 0.005 s. Aids are at endpoint time every 0.05 s. IMU and
aid noise use separate SeedSequence child streams. Reference generation uses
the existing sensor boundary every 0.2 s. Analytical state is archived separately
and is not an estimator, seed or detector input. Midpoint quadrature is still an
approximation; no dynamic feasibility or motor/control model is asserted.

Each of 12 base records is 40 seconds / 8001 packets, generated once after the
source/config/test/protocol archive is frozen. Store canonical raw packets,
reference JSONL, analytical audit, hashes and full per-window input snapshots.
Score five windows ending 20,25,30,35,40 seconds. These overlapping windows and
paired variants do not supply independent sample counts or confidence coverage.

Nine rich-motion bases each receive six paired variants (270 fits):

- NOMINAL: require usable NO_DRIFT_EVIDENCE_IN_THIS_RECORD.
- PRIMARY_DRIFT and REFERENCE_DRIFT: respective scalar drift 0.00025 rad/s from
  zero; require LOCAL_LINEAR_DRIFT_EVIDENCE. This is relative disagreement,
  not automatic localization of the faulty source.
- COMMON_DRIFT: both channels drift together at that rate. Require no relative
  alarm or a safe local-envelope/residual refusal; distinguish unavailability
  from usable no-change evidence. This does not prove common drift is detectable
  or safely absent.
- GYRO_BIAS: [5e-5,-4e-5,8e-5] rad/s; require usable no-change evidence rather than
  falsely declaring primary/reference drift.
- BAD_POSITION: alternating +/-0.15 m at aiding epochs; require local-envelope,
  residual or initialization refusal, not a usable conclusion.

Three weak bases only receive NOMINAL (15 fits): every window must return
UNAVAILABLE_SENSOR_INITIALIZATION. A no-change/available answer fails this target.
All 285 outcomes are retained. Individual errors become failed cases, without
selection, retuning or retries. An unexpected nominal alarm or refusal remains
a holdout failure, even if the detector correctly refuses uncertainty elsewhere.

Five fixed 40-second wall-paced live checks reuse specified new bases with real
matrix workers and the bounded process logger; no allocation-pressure injection:

1. Turning nominal: require usable windows 20/25/30/35, with those conclusions
   expired before the run ends. The just-submitted 40-second job may be canceled.
2. Primary drift + reference dropout at 32.6 s: disagreement before fault;
   UNAVAILABLE_REFERENCE_AGE at 32.655 s.
3. Reference drift + primary epoch change at 32.6 s: disagreement before fault;
   UNAVAILABLE_PRIMARY_SOURCE at 32.6 s.
4. Gyro bias + stale reference at 32.6 s: usable no-change before fault;
   UNAVAILABLE_REFERENCE_TIMESTAMP at 32.6 s.
5. Weak motion + reference epoch change: computed windows remain unavailable,
   then UNAVAILABLE_REFERENCE_SOURCE at 32.6 s.

Faulted cases require windows 20/25 returned before failure, and usable cases
require those two early conclusions to expire. Later work is governed by real
completion/source identity and may be discarded; never require old conclusions
to remain available after source failure. No accepted result at/after failure.
Require truthful availability, expected fit status, owned worker/window/epoch/
generation/age, alarm-only authority, ring/job bounds, acknowledged complete logs,
all processes/threads reaped and each close <=2 s. Keep 4 s result age, 10 s worker
wall timeout, 0.02 rad final local envelope, residual RMS<=2 and 3.5-sigma decision.

Offline work uses three processes, then live checks use two fresh actor workers
in parallel; this is a declared concurrency condition. Every live whole shadow
callback must be <=5 ms. Keep all maxima/quantiles and packet-release lateness
separately. Generation, pacing, oracle-to-reference context, raw files and audit
I/O remain outside callback timing; no primary control-loop guarantee follows.

Overall PASS requires all 285 classifications, all five functional live cases,
all live finite timing targets, and unchanged frozen sources/base inputs. No
runtime changes or acceptance threshold edits after results. Earlier ten-minute
same-process FAIL and isolated-config PASS retain their original scopes; this
holdout never automatically activates a default mode or grants control authority.

Rotation convention reference: the primary [PX4 Matrix Euler implementation](https://github.com/PX4/PX4-Matrix/blob/master/matrix/Euler.hpp).
Generator formulas are implemented locally and tested independently; PX4 code,
an external dynamics backend or a new navigation library is not imported.
