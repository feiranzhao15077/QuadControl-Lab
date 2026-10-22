# Level 3: turns, retreat and safe rejection

_Frozen before physical runs, 2026-10-20. Development only; independent Phase 7 remains pending._

---

| Case | Shared tree solids | Expected physical result | Additional gate |
| --- | --- | --- | --- |
| slalom | 10 trees / 40 boxes | Full takeoff, crossing and landing | Positive y >=0.75 m followed by negative y <=-0.75 m; >=3 heading changes over 30 degrees |
| dead_end | 11 trees / 44 boxes | Enter local cul-de-sac, retreat, go around, land | Enter x >=-1.5 m at abs(y) <=0.5 m, then retreat to x <=-2.5 m |
| sealed | 48 trees / 192 boxes | Certified stop/hover, then terminal FAILED | Three failed scans; NO_CERTIFIED_PROGRESS by 60 s; zero cruise segments |

Exact centers, dimensions, component IDs, colors, seeds, starts/goals and geometry
hashes are in `configs/autonomy/forest_level3.json`. Every solid is shared by depth
generation, continuous collision audit and Unity rendering. The sealed scene uses
an irregular dense ring of trunks with physical gaps smaller than the body
envelope; it is unreachable under the frozen fixed-altitude operating envelope.
It is a naturally blocked scene, with no injected sensor or controller fault.

All Phase 6 v2 parameters and gates remain inherited unchanged: 1 ms physics,
0.15 m/s reference, 0.25 m/s actual speed, 0.10 m tracking error, 0.25 m surface
clearance, 20 m executed reference path, 450 s task budget and 2 s planner budget.
Ground, rotor, controller, aiding, uncertainty margins and depth settings retain
their previously passed definitions. Python remains the only plant/time owner.

Both IDEAL_BENCHMARK and ESTIMATED must run each case in fresh processes. The two
reachable cases must complete contact dwell and motor decay. Sealed must preserve
the prior certificate through its 2 s stop curve, stop within 0.50 m / 5 s, hold
at <=0.02 m/s for the existing dwell and 3 s hover, then end FAILED. This is
simulation termination while hovering, not automatic landing or a real-flight
emergency guarantee. The acceptance suite may pass an expected rejection; that
does not rename the failed mission to COMPLETED.

Preflight pose probes use separate stationary scheduler-generated sensor views
at candidate endpoints to check measurement certificates and scene geometry. They
do not integrate a moving vehicle, execute a controller, or count as physical
acceptance. Their poses/paths never enter the production navigator. Actual flight
must use the existing formal plant, controls, observation provenance and FSM.

Independently reconstruct all occupied voxels and FSM transitions; audit every
1 ms swept interval and physical terminal response. Compute turn/retreat gates
from recorded committed reference points, not an optimistic candidate route.
Pin the catalog and initial/final numerical source closure. Retain all failures
and original source archives. No threshold relaxation or truth fallback.

Actual Unity Editor Play Mode must replay a completed slalom mission and a failed
sealed mission, preserving source CSV hashes, time, pose and shared geometry.
Natural/audit layer toggles must not advance the source. Failed replay must show
MISSION FAILED rather than presenting replay completion as task success. Capture
natural flight, terminal and audit screenshots for both.

Scope remains static simplified solid canopies, known flat ground, fixed 2.5 m
cruise, ideal aided localization and explicitly identified support-plane-filtered
finite-FOV volume depth. GPS errors, realistic IMU/depth noise, Level 4, independent
80-task Phase 7 acceptance and real flight remain separate work.
