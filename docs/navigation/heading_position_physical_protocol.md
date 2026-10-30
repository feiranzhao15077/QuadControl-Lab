# Position-seed shadow formal-plant integration v1

Declared 2026-10-30 before all eight physical attempts. Production runtime stays
unchanged. This is known-scene/known-seed integration regression after synthetic
holdout, not a fresh forest holdout or a real flight. Use the existing formal
Python RK4 plant, motor/controller model, estimated-only control, epoch-bound
fixed heading certificate, sensor noise, covariance/NIS gates and numeric cutoff.
Truth is allowed only at existing sensor generation and independent audit bounds.

Eight predeclared runs, each exactly once and with complete records retained:

1. Nominal no-shadow baseline.
2. Nominal position/IMU-seed shadow + numeric V3 transport + process JSONL logger.
3. Primary heading ramp 0.00015 rad/s, no-shadow baseline.
4. Same ramp with the new shadow: require relative disagreement.
5. Nominal new shadow, reference epoch changes at 22 seconds: require a usable
   window-20 result, then UNAVAILABLE_REFERENCE_SOURCE at 22.000 seconds.
6. Heading ramp with new shadow, reference dropout at 22 seconds: require a
   disagreement from window 20, then UNAVAILABLE_REFERENCE_AGE at 22.055 seconds.
7. Hover-only reference, no-shadow baseline.
8. Same hover reference with new shadow: require unavailable initialization in
   both windows, never an available no-change conclusion or alarm.

The established reference design is 0.35 m excursions, one four-segment cycle,
4.15 s per segment and 5 s hover at each end (26.6 s total). Hover-only cases
explicitly override only distance to zero; segment timing, plant, noise and
gates stay fixed. This is not reduced sensor noise or a stronger hidden prior.
All runs start airborne and end airborne with motors running, not takeoff or
landing certification. The existing known map supplies numerical audit geometry,
not an observed-map perception claim.

Nominal and heading-ramp positives must return exactly windows ending 20 and 25 s,
with available NO_CHANGE_EVIDENCE / HEADING_DISAGREEMENT respectively. The window-20
conclusion must expire under the original four-second result age. Source-fault
cases require exactly the pre-fault window-20 result, latch at the stated time
and accept no result thereafter. Weak cases require exactly both computed
results UNAVAILABLE_LOCAL_MODEL with fit UNAVAILABLE_SENSOR_INITIALIZATION and
INSUFFICIENT_CURVATURE_EXCITATION; safe refusal is not usable flight monitoring.
These are actual availability hypotheses: an unexpected refusal in a positive
case fails this integration target rather than being counted as a safe pass.

Keep the position/IMU seed's final local center explicit, its 0.02 rad correction
and RMS<=2 / 3.5-sigma gates, and its insufficient-excitation refusal. Check that
the position seed actually ran, not a silent legacy fallback. No estimator,
controller, certificate, process covariance, source guard or latency threshold
is retuned based on results. No control/certificate action follows from alarms.

Each monitored case must equal its corresponding no-monitor baseline byte for
byte in samples.csv, controls.jsonl, estimation.jsonl and heading-perturbation.jsonl.
That gives five matched comparisons. The nominal baseline must reproduce the
historical physical state hash. Independently reconstruct the reference sensor
from committed plant CSV and its separate RNG, including missing deliveries.
Require original physical/covariance gates, main COMPLETED / estimator READY,
formal-plant authority and exclusively ESTIMATED controller inputs in every case.

Require owned worker/window/epoch/generation/age identities, <=4001 sensor rows,
zero parent SensorSample retention, <=1 running/<=1 pending job, stopped availability,
complete acknowledged process logs, capacity respected, and all child processes /
sender/receiver threads reaped with each close <=2 seconds. The whole shadow
source/observer/log submission callback must remain <=5 ms in all five monitored
cases. This finite measurement does not time or certify the full control loop,
nor does it solve same-process primary GC or OS scheduling.

Run with three physical actors in parallel. Freeze source/config/protocol/tests
before the campaign; retain every failure and incomplete case, with no retries
or post-result gate changes. Earlier campaigns retain their original statuses.
Passes do not automatically change any existing flight default. The new audit
tests target false positives such as unavailable positives, absent fits, missing
seed diagnostics, stale results, excessive residuals and incomplete logs.
