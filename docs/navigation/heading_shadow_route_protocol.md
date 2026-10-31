# Delivered-position guard V4 and longer turning-route validation

Frozen 2026-10-31 before physical attempts. Explicit optional model:
ALARM_ONLY_HEADING_SHADOW_DELIVERED_POSITION_GUARD_V4. Computation is the same
correlated position/IMU seed and final joint fit as V3. No default activation,
control/certificate authority, numerical threshold change or automatic rearm.

## Input contract

Only V4 receives the packet after the existing main PositionTransport and before
the main estimator. Legacy models retain their old pre-transport tap. Record the
actual input stage in the manifest. At every declared aiding epoch (0.05 s),
absence of a delivered position latches UNAVAILABLE_POSITION_AID immediately.
Any delivered position with a different timestamp/source latches
UNAVAILABLE_POSITION_TIMESTAMP_OR_SOURCE. No interpolation or retimestamping.
Health failure precedes result polling, increments generation and discards stale
work. Restored positions cannot resurrect this monitor; a new independent record
would require separately authorized initialization. The primary estimator's own
0.15 s freshness rule, covariance, gains and certificate are unchanged.

## Frozen physical cases

One new complete known forest with 40 irregular ground-based AABB obstacles,
seed 20261031680. Uniform centers [-8.7,8.7]^2, widths/depths [0.3,0.85] m and
heights [2.5,5.7] m; round six decimals and reject only candidates whose inflated
boxes block a planned reference segment. Store geometry, draw count and digest.
This is map-only route design, not outcome-dependent physical candidate selection.

Airborne start [-4,-2,2.5] m. Thirty 0.35 m rest-to-rest quintic moves, alternating
east with north/south; net east 5.25 m, north 0.35 m. Each takes 4.15 s;
initial/final holds 5 s. Total 134.5 s and nominal reference length 10.5 m.
These are longer preplanned waypoint regressions, not general long-range flight,
unknown-map navigation or a perception-based forest planner. Plant dynamics own
all physical states. No takeoff/landing or safe-hover recovery assertion.

Six attempts, each once, maximum three executor workers:

1. Healthy transport baseline and V4 monitor, seeds 20261031681/682/683
   (measurement / primary heading / independent reference).
2. Same seeds with a single scheduled fix dropped at 62.000 s (duration 0.05 s),
   baseline and monitor. Main should complete; monitor must latch at 62.000 s
   and stay unavailable after the next delivered fix at 62.050 s.
3. Persistent position drop from 62.000 s, duration 100 s, seeds
   20261031691/692/693, baseline and monitor. Monitor latches at 62.000 s;
   main rejects stale aiding at 62.105 s and terminates the numerical experiment
   before any subsequent control/physics. This is expected refusal, not landing.

## Acceptance

Keep the prior matched-noise, full consider-covariance, physical cutoff and
tracking/speed/clearance gates. Main COMPLETED/READY for healthy and single-drop;
FAILED/INVALID only at the prescribed stale-aiding rejection for persistent drop.
Only ESTIMATED controls; no truth fallback, reset, failover or recovery authority.
Main CSV, control, estimate, heading and position-transport files must be complete
byte-identical in all three baseline/monitor pairs (15 files).

Healthy monitor accepts exactly ends 20,25,...,130 s as available NO_CHANGE_EVIDENCE,
23 windows. Each must expire at its existing four-second age, including 130 s.
Loss cases accept exactly ends 20,25,...,60 s (nine each); expire exactly ends
20,...,55 s before the fault, latch at 62.000 s with no later acceptance or
resurrection. Require actual correlated seed, proper final center, convergence,
0.02 rad / RMS 2 final limits, source identity/age, bounded 4001-sample numeric
ring, one running/one pending job, fully drained bounded process logs and reaped
owned workers/threads. Reconstruct the independent reference from physical CSV/RNG.
All three full sidecar callbacks <=5 ms required separately from functionality;
not a full-control-loop or hard-real-time claim. BLAS/OMP/MKL thread counts = 1.

Archive source/config/protocol/tests before submission, preserve every attempt
and failure; no physical retry, omission or post-result criterion adjustment.
The earlier availability FAIL and label-error FAIL/post-audit remain unchanged.
Known gravity, zero acceleration bias, precision position/independent reference
assumptions and common heading drift blind spot remain. No V4 long-pressure or
real-sensor qualification is inferred from V3 results.
