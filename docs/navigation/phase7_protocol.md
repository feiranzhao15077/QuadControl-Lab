# Phase 7 independent acceptance

_Frozen 2026-10-21, before any acceptance flight. Catalog version 1._

Run 80 new, distinct tasks: 20 each for known_truth, known_estimated,
observed_truth and observed_estimated. Every task includes ground takeoff,
navigation, goal dwell and landing contact/motor decay. Each group contains
four tasks from each of five predeclared static-box families: single post,
wide passage, occluded pair, irregular cluster and opposing turns. Geometry,
starts/goals, quarter-turn orientation, translation and generator seeds are
fully materialized in configs/autonomy/phase7_acceptance.json. No development
case is reused; the 80 geometry hashes and seeds are distinct. Seeds drive
scene generation, not sensor noise: all measurements retain ideal assumptions.

Catalog SHA-256:
`759418b5881be41cf2e2de62aa6ad15f4bfa88509dc91693f59ab909921d5ca0`.

All 80 tasks remain in their original denominators. Completion requires **20/20
in every group**, zero collisions/clearance violations, correct observation
provenance, no truth fallback, completed contact dwell and stopped rotors. A
planning rejection, deadline, interrupted task or audit failure is not a success.
Do not replace unsuccessful tasks, resample maps, tune controllers or relax
thresholds after observing results. Four additional, preselected _01 repeats,
one per group, must reproduce their original complete state digest bit-for-bit.
Those diagnostics are separate from the 80-task denominator.

Retain Phase 6 v2 plant/controller/estimator and physical limits: formal Python
1 ms RK4, 100 Hz inner / 20 Hz outer control, rotor lag 0.02 s, reference speed
0.15 m/s, actual speed <=0.25 m/s, tracking error <=0.10 m, surface clearance
>=0.25 m, navigation reference <=20 m, task time <=450 s, planner <=2 s and
20,000 expansions. Original target/hover, tilt, acceleration, jerk, saturation,
estimation error/covariance, contact and motor-stop thresholds remain inherited.
Known-map corners retain the prior 6 s dwell; observed-map navigation retains
its 1 m horizon, settle/scan gates and cumulative path/time budget.

Known tasks use the existing complete-map planner and checked rest-to-rest
reference, including vertical launch/landing. Observed tasks use the existing
FullMission coordinator and accepted-localization/depth interface. Their
navigator receives no complete geometry, reachability witness, group or catalog
metadata. Truth geometry remains confined to sensing/display/independent audit
for observed navigation. All static obstacles extend above any feasible
overflight height; both map cohorts cross at the inherited 2.5 m cruise plane.

Static analytical route witnesses only establish physical geometric reachability
and launch/landing space. They are never sent to the navigator and do not
pre-screen sensor-planner performance. No acceptance plant or moving navigation
probe runs before the catalog is frozen. Interface tests use a separate seed.
The old 2 s truth-prefix digest is checked once after the sole shared-runner
change: logging physical final contact/rotor evidence for known-map landing too.
No numerical update, gain, sensor model or state advance changes.

Archive the complete actual dirty source closure before the batch. Every case
gets its own source snapshot, case/result identities, process PID and durable
exit-code record, full-rate samples, clearance trace, 50 Hz display trace,
controls, and estimator/depth/map/mission logs as applicable. All failures stay
preserved. Fresh case processes run with at most four workers; per-child wall
timeout is 3,600 s. A 3 GiB free-disk reserve prevents new launches. Resource
stoppage or missing/unadjudicated tasks leaves the gate INCOMPLETE, never PASS.
Resume skips only adjudicated tasks and refuses to silently rerun started ones.

Independently reconstruct the full 13-state SHA digest from every 1 ms committed
sample. Pair every state interval with its recorded RK4 dense-curve deviation
bound, recompute exact chord/obstacle and boundary distances, and verify every
surface-clearance lower bound and count. Bounds are numerical certificates for
the declared RK4 continuous extension, not unknown real intersample dynamics.
For observed tasks reconstruct occupied voxels from packets plus accepted pose,
and audit FSM/corridor/source provenance. Check original control/estimator gates,
full landing evidence, route/time/planning limits, and final goal XY.

Preselect p7_known_estimated_01 and p7_observed_estimated_01 for actual Unity
6000.3.15f1 acceptance through terminal completion. Check native coordinates,
source time, complete geometry, acknowledged play/pause/reset and stale /
disconnect pose hold. Capture the actual rendered Game view at up to 4 Hz after
end-of-frame, keeping per-image source indices, simulation times and source CSV
hashes. Encode those actual images into MP4 with their recorded simulation-time
intervals. No constructed flight animation or second physics engine is allowed.
Video tooling is tested first on a historical development recording, excluded
from Phase 7. Both frozen representative cases must appear in the final report
even if the acceptance gate fails; failed cases are labeled as such.

The finite, stratified task set supports conclusions only within this declared
static-box and ideal-measurement operating envelope. No general reliability,
global stability, realistic GPS/IMU/depth noise, moving-obstacle, photographic
inspection, HIL, hardware or real-flight safety claim follows from passing.
Previous independent fault-response experiments remain separately linked; this
80-task nominal campaign is not a new fault-injection or combined-fault test.
