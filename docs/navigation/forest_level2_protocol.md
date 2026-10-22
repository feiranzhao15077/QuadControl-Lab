# Level 2: mixed-density tree clusters

Version 2, frozen 2026-10-20 before its physical flights. Development increment; independent
Phase 7 acceptance remains separate. Exact source is `configs/autonomy/forest_level2.json`.

| Property | Frozen value |
| --- | --- |
| World | 20 x 20 x 6 m; known flat support plane |
| Trees | 17 irregular centers, seed 2026102002 |
| Shared solids | 17 trunks + 51 tiered canopy boxes |
| Start / goal | (-5,0,2.5) to (5,0,2.5) m |
| Clearings | Radius 1.5 m at both endpoints |
| Reference / actual speed | 0.15 / <=0.25 m/s |
| Max tracking / min surface clearance | 0.10 / 0.25 m |
| Planning / path / full mission | 2 s / 20 m / 450 s |
| Required progress | >=12 certified local plans, >=2 map revisions per arm |

Central, northwest, northeast, southwest and southeast clusters coexist with sparse
gaps and isolated trees. The direct crossing is blocked; a bounded inflated-volume
detour and complete launch/landing capsules must be independently feasible.
The southern bypass must also be clear with an independent conservative 1.70 m
inflation along the frozen preflight polyline. That geometry-only audit route is
never supplied to the navigator; actual flight retains the original inflation
and observed-map certificates. The rear trunk `tree-02.trunk` must be hidden by
`tree-01.trunk` from the frozen
probe origin, leave all six-view packets unchanged when removed, and become visible
after the frozen viewpoint translation. This tests measured occlusion rather than
screen-space appearance. Canopies are solid blocks, not real foliage.

All Phase 6 v2 control gains, physical models, estimator, sensor settings, fault
policy, braking reserve and acceptance thresholds are inherited unchanged. Python
remains the sole plant/time owner. Sensor packets and accepted localization alone
enter the navigator. Complete geometry, cluster IDs and probe identities remain
in the composition/display/independent audit owners.

Both fresh-process physical runs must complete takeoff, observed-map detour, goal
dwell, landing contact and motor stop. Record initial/final numerical source hashes
and the immutable spec. Reconstruct every map update and audit every 1 ms swept
volume. Retain failed runs with their original source and identity.

Actual Unity Play Mode must match all 68 rendered bounds/colors, 17-tree identity,
floor extent, clearing positions and committed states through COMPLETED. Check
natural/audit toggles while paused and capture the three forest screenshots.

The scope remains fixed-height flight, ideal IMU/position/yaw aiding and explicitly
identified ideal support-plane-filtered finite-FOV volume depth. GPS errors, IMU
bias/noise, depth noise, moving obstacles, Levels 3-4 and Phase 7 are separate work.

Version 1 is preserved in `forest_level2_v1.json` and its original source/run
archives. Its southern edge and southeast cluster formed a long occluded detour.
Once the completed truth-reference prefix plus even obstacle-free remaining
distance exceeded 20 m, both development workers were explicitly aborted. This is
an incomplete rejected development attempt, not a completed control-failure trial.
Version 2 translates tree-05, tree-15 and tree-16 farther south and shifts isolated
tree-17 0.8 m west, retaining mixed spacing and opening the wide bypass appropriate
to Level 2. No inherited safety or task limit is relaxed.
