# Explicit fresh-record monitor rebuilding V5

Frozen before physical attempts, 2026-10-31. Optional model
ALARM_ONLY_HEADING_SHADOW_EXPLICIT_REBUILD_V5; numeric-only owned execution.
Rebuilding concerns local monitor availability, not flight certification,
controller recovery, heading-certificate renewal or primary estimator reset.
No default activation or automatic restart on returned position.

## Admission, identity and data fence

An explicit request has time, distinct record ID and reason. At most one request
and one successful rebuild per session. Require an existing latched position-loss
failure, primary's preceding READY status, current position/primary heading and
independent reference with original source epochs, finite complete IMU interval,
next contiguous observed boundary, and a live idle owned worker with no queued
old result. Reject other faults, missing/stale/changed aids, invalid primary,
busy/dead/undrained worker or exhausted budget without clearing the old failure.
The primary may still independently reject any subsequent/current update.

On acceptance clear sensor/reference rings, fitted result and accepted metadata;
increment generation, create a distinct record ID and absolute origin, remain
unavailable. Do not reset RNG, primary estimator or control. Only the sidecar's
first boundary packet discards the preceding interval; the main packet is intact.
The first complete new 20 s window can then be submitted; all worker metadata
includes record ID, origin, generation, unique job ID and epochs. No pre-fence
sample or old result can supply a new conclusion. A first valid new fit logs
REBUILD_VALIDATED with scope FRESH_LOCAL_MONITOR_WINDOW_NOT_FLIGHT_CERTIFICATE.
Original fault/start/validation events remain in the log. No worker spawn/join
on the main callback; reuse one healthy owned worker and preserve queue bounds.

Retain position/IMU GLS seed, free initial position/velocity and final gyro biases,
0.02 rad correction / RMS 2 / 3.5 sigma / source-age gates. Conclusion expiry
and the four-second lifetime/five-second evaluation availability gaps remain.

## Frozen formal-plant cases

Established known-map 134.5 s, 10.5 m turning route and geometry from the prior
route study, with fresh noise. It is integration on that known route, not another
unseen forest. Exactly five attempts, one each, three executor workers:

1. Short-drop baseline: one position dropped at 62 s, returns at 62.05 s.
2. Same with V5 and no request: stays latched, main completes.
3. Same with an explicit predeclared request at 64 s for REBUILT_1: main completes;
   record INITIAL uses generation 0 and ends 20..60 s (nine available windows).
   Position loss latches at 62 s. New origin 64 s, generation 2, ends
   84,89,...,129 s (ten available windows); none accepted in [62,84).
   Expire original ends 20..55 and every rebuilt end 84..129, eighteen total.
4. Persistent-drop baseline: position missing from 62 s, primary refuses at
   unchanged 62.105 s stale-aiding guard.
5. Same with V5 explicit request at 62.1 s: request rejected for missing current
   aids, monitor remains latched and main still refuses at 62.105 s.

Short-drop cases share measurement/primary/reference seeds 20261031741/742/743;
persistent-drop pair uses 20261031751/752/753. Paired streams are intentional,
not independent safety trials. Three monitor/base pairs must match all five full
CSV/control/estimate/heading/position-transport files, fifteen file comparisons.

## Frozen acceptance and retention

Exactly five physical manifests, all original physical/covariance/cutoff gates,
three completed short-drop cases and two expected persistent refusals.
Only ESTIMATED control, no truth fallback/reset/failover, no step/control after
the prescribed primary refusal. Independent reference is reconstructed against
CSV/RNG over full completed duration or the predeclared refusal horizon.
All required fresh windows must actually be available and match namespace/origin,
generations and sources. Ring <=4001 raw samples; one running and one pending
job; complete bounded drained logs and all owned resources reaped.
All three measured sidecar callbacks <=5 ms required separately from function.
BLAS/OMP/MKL thread counts = 1; no full-loop or hard-real-time claim.
Source/config/protocol/test archive frozen before submission; preserve all errors
and failures without retry, omission or post-outcome criterion adjustments.

Previously failed campaigns and their separate post-audits stay unchanged.
Known gravity/zero acceleration bias/precision position/reference assumptions,
common heading drift blind spot, airborne-only scope, and lack of real-flight,
takeoff/landing or V5 long-pressure qualification remain.
