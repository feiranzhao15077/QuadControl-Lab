# Position-seed shadow: fresh map / noise formal-plant regressions V1

Frozen before candidate physical flights on 2026-10-30. Configuration:
`configs/autonomy/heading_position_holdout_v1.json`; runner:
`tools/accept_heading_position_holdout.py`. Prior known-scene PASS and every older
FAIL remain unchanged. This is a new finite local-calibration study.

## Declared inputs and attempts

Two new maps each contain 40 irregular closed AABB trunks, generated once by
PCG64 seeds 20261030881/882. Uniform centers in [-8.7,8.7]^2, widths/depths
in [0.3,0.85] m, heights [2.5,5.7] m, ground bases; reject centers within
2.4 m of the calibration square center (start_xy + [0.175,0.175]) or 1 m
of any accepted trunk center. Keep the first 40 accepted trunks, round six
decimals, retain exact boxes and full case digests in configuration. Draw counts
are retained. These design-only geometric rejections use no sensor/flight score.
Starts are [-3.5,-2,2] and [3,2.5,3.25] m in the inherited [-10,-10,0] to
[10,10,6] m world. These are new known maps, not unknown-map navigation.

Two sensor-seed triples per scene: 20261030901/902/903, 911/912/913,
921/922/923, 931/932/933 (measurement / primary heading / independent reference).
They replace RNG seeds only; noise distributions and original physical,
covariance, estimator, NIS and monitor decision gates stay fixed.

For each of four scene/seed combinations run nominal baseline, nominal monitor,
drift baseline, drift monitor: 16 attempts. Drift is 0.00015 rad/s, characterized
with the existing drift audit; it never changes control or certificate authority.
Add scene1/seed1 reference epoch change at 22 s paired to its nominal baseline;
scene2/seed2 reference dropout at 22 s paired to its drift baseline (2 attempts).
Add scene2/seed1 zero-distance hover baseline and monitor (2 attempts).
Exactly 20 attempts, three executor workers maximum, one physical manifest each;
OPENBLAS_NUM_THREADS, OMP_NUM_THREADS and MKL_NUM_THREADS fixed to 1;
no retries, omission or outcome-dependent changes. All errors/failures retained.

Calibration reference remains distance 0.35 m, one cycle, 4.15 s per segment,
5 s initial/final holds, duration 26.6 s; only hover sets distance zero.
The plant owns all physical states. Airborne, motors running, no takeoff/landing.
Preflight checks all segments against inflated geometry without running the plant.

## Frozen acceptance

Reuse the prior exact physical/covariance and position-seed monitor audits.
Nominal accepts windows ending 20/25 s as available NO_CHANGE_EVIDENCE;
drift accepts both as available HEADING_DISAGREEMENT. Healthy prior conclusions
expire. Epoch fault latches UNAVAILABLE_REFERENCE_SOURCE at 22 s; dropout
latches UNAVAILABLE_REFERENCE_AGE at 22.055 s; only the 20 s window is accepted
in each fault case and no result resurrects availability. Hover accepts both
computations as unavailable local model / insufficient curvature excitation.
Monitor remains ALARM_ONLY, local correction <=0.02 rad, whitened RMS <=2,
existing seed curvature/rank and source/result identity/age limits unchanged.

All 11 monitored/base pairs must have identical complete samples.csv,
controls.jsonl, estimation.jsonl and heading-perturbation.jsonl bytes. Verify
actual manifest world payload digest and all declared sensor RNG seeds.
Formal main status COMPLETED/READY and estimated-only controls required.
All jobs/rings/logs remain bounded, all owned processes/threads reaped, logs
fully acknowledged and drained. Every positive required window must be present;
unavailable or missing results fail positives. Preserve all 20 attempts.

Separate functional result from finite shadow callback target <=5 ms in all
11 monitored cases. Functional PASS with a timing miss is explicitly
LATENCY_TARGET_NOT_MET, never overall PASS. This measures sidecar callback wall
time, not the entire control loop or hard real time. Source/config/protocol/test
archive and SHA256 set are frozen before executor submission and must not change
during the formal campaign. No runtime algorithm/default setting changes.

## Interpretation

Four paired scene/noise combinations are finite regressions, not independent
population safety evidence: static geometry does not excite sensors, reference
shape is shared, and paired noise is intentionally reused across conditions.
This studies local calibration in fresh maps, not a forest traversal planner,
obstacle perception, real sensor bias learning or real flight. Independent
reference, precision position, known gravity and known zero acceleration bias
assumptions persist; common heading drift is still a blind spot. Alerts do not
correct heading or authorize recovery. Same-process GC timing limitations and
older failed experiments are not reclassified. No automatic default activation.
