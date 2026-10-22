# Level 1: irregular sparse forest

Frozen 2026-10-20 before physical runs. Exact geometry, seed and thresholds are in
`configs/autonomy/forest_level1.json`, pinned to the passed Phase 6 v2 protocol.
This is a scene-development increment, not Phase 7 independent acceptance.

The 20 x 20 x 6 m world contains seven irregularly positioned trees. Each has one
solid box trunk and three overlapping solid canopy boxes: 28 authoritative solids.
Unity renders those same solids with bark/foliage colors. Depth generation and
continuous collision audit use their exact bounds; no decorative tree volume is
added. Forest floor, clearing circles and pad symbols are paint on known flat
ground. This is an intentionally simplified solid-canopy model, not real foliage.

Start/goal cruise coordinates are (-3,0,2.5) and (3,0,2.5) m. Both feedback arms must
complete ground takeoff, observed-map detour, goal dwell, landing and motor stop.
The direct route must be obstructed and a feasible wide detour must exist. Before
arming, the full vertical swept capsule must be certified using depth measurements.

All Phase 6 gains, 1 ms physics, rotor/ground models and limits remain unchanged:
reference speed 0.15 m/s; actual speed <=0.25 m/s; tracking maximum <=0.10 m;
surface clearance >=0.25 m; planning deadline 2 s; path length <=20 m; task time
<=450 s. All inherited flight, arrival, estimator, contact and actuator gates apply.
Require at least two certified local plans and two observed-map revisions. Plant
truth remains confined to sensor generation and independent audit in estimated mode.

Fresh child processes record both physical flights. Initial/final numerical-source
hashes and frozen spec identity must agree. Every observed voxel is reconstructed
from packets and accepted localization. Every 1 ms flight interval receives the
continuous swept-volume audit. Failures are retained and never relabeled as success.

Actual Unity Play Mode must match the recorded states and 28 rendered box bounds,
material colors, forest-floor extent and two clearing centers. Natural/audit display
layers must toggle while paused without changing source state/time. The complete
estimated task must display TAKEOFF, NAVIGATE, LAND and COMPLETED, with no Unity
Rigidbody or Collider. Capture natural flight/completion and audit screenshots.

Scope remains static trees, flat known ground, fixed cruise plane, ideal aided
localization and explicitly identified ideal support-plane-filtered volume depth.
More difficult forests and independent Phase 7 cases are separate increments.
