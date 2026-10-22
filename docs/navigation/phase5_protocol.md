# Phase 5 sensor-observed map protocol

The executable v3 protocol is configs/autonomy/phase5_observed_map.json, frozen
before this stage's experiments. It pins Phase 2/3/4 hashes. This is a fixed-altitude
development increment at ENU z=2.5 m, not independent final acceptance or real flight.
Both explicit feedback arms run an initially unseen detour and an occluded pair of
obstacles. Goal completion is stationary hover; Phase 6 connects full missions.

Fast-Planner's separation of depth/pose mapping and planning is an architecture
reference (repository/revision/license in phase0_audit.md). This increment installs
no ROS/planning dependency and copies no third-party implementation.

Each ideal depth exposure is 12×8 pixels over 120°×120°, maximum range 4 m, every
0.05 s. Six calibrated gimbal directions are sampled sequentially, not at one
instant. Pixels report a center-ray first-hit range and a conservative radial
free-space bound covering the entire angular pixel. The latter minimizes radius
over each box intersected with the actual pixel cone, by analytic active-set
enumeration in 3D (faces, edges and vertices) with a pessimistic 1 µm arithmetic
guard. Perspective overlap is only a broad-phase filter. Finite center rays alone
cannot certify the space between rays. Boundary-plane ranges are included. Packets
contain timestamps, committed indices, calibration identity and ranges, without
true world pose, box identity, hidden faces or complete obstacle geometry.

Only the privileged sensor generator and independent audit own the truth world.
ObservedNavigator owns only protocol bounds, target, observation-derived occupancy,
free-space certificates and reference history. It receives depth packets paired
with the same accepted control observation, at the exact timestamp and physics index.
ESTIMATED mode uses the unchanged aided IMU estimator; simulated position/heading
fixes remain explicitly truth-derived measurement models. There is no truth fallback.

Occupied 0.25 m voxels come only from measured first-hit endpoints transformed by
accepted localization. Planning conservatively blocks their vertical columns on
the fixed cruise plane. Unknown space can appear in an optimistic candidate route,
but no candidate motion is executable until its entire enclosing swept volume is
certified. The original 1.20 m body/clearance/tracking/braking inflation is retained.
For depth projection, expand every query by the 0.05 m position budget plus
2R sin(1°/2) for the attitude budget at R=4 m. Occupancy uses the same uncertainty.

Bootstrap uses six sequential views and their radial lower bounds. Initial pose
validity assumes only a collision-free enclosing vehicle sphere, checked independently;
it supplies no free launch-area map. With pose-origin spread <=0.005 m and observed
attitude spread <=0.1°, the six 120° cube-face views cover the sphere outside that
initial vehicle envelope despite the frozen localization budgets. The 90° face
cones have >12° angular margin inside these views. The derived free sphere is
capped at 1.5 m and must cover the required 1.20 m envelope. Failed bootstrap cannot
be repaired with truth geometry.

Subsequent continuous free-space certificates combine previous certified spheres
and recent depth frusta. Adaptive box subdivision checks all regions intersecting
the requested capsule: a whole box must lie inside a certified sphere or a measured
free frustum, otherwise subdivide; reaching depth 5 without coverage rejects it.
Only boxes proven wholly outside the capsule may be omitted. There is no sample-only
collision argument. All accepted intervals additionally undergo Phase 4's independent
RK4 dense-curve swept-sphere audit against complete geometry.

After each <=1 m committed segment, hold at least 3 s and require <=0.03 m estimated
position error, <=0.02 m/s speed for 0.5 s. Failure to settle by 8 s terminates the
experiment. Replanning has a 2 s wall deadline, bounded expansions and the existing
reference derivative limits, with reference speed <=0.15 m/s. A complete frame scan
can trigger another attempt; three scans with no certified progress terminate hover
as NO_CERTIFIED_PROGRESS. This is a local observability/planner result, not a proof
that no path exists in the unknown world. No gain or state reset repairs a failure.

Frozen flights must finish by 360 simulated seconds with executed reference length
<=20 m. Retain Phase 2/3/4 gates: maximum tracking error 0.10 m, actual speed 0.25 m/s,
surface clearance >=0.25 m, and all estimator, allocation and saturation gates.
Each reachable case must have >=1 replan and >=2 map revisions. The occluded-pair
case must discover the hidden obstacle after >=0.10 m translation and must change
its remaining route after a new observation. Sensor audit identities prove discovery
timing but are never exposed to the navigator. Same visible measurements and accepted
poses must produce the same map/decision even when hidden truth geometry differs.

Separate rejection cases inject stale depth at t=2 s (reject by 2.06 s), exhaust the
planner budget (reject by 2 s), and enclose the launch in walls that prevent a
certified step (reject by 3 s). Preserve failure context and terminate before the
next plant commit after rejection. These are experiment termination tests; validated
in-flight fail-safe stopping under arbitrary sensor faults remains Phase 6.

Unity may show complete geometry only as a labeled audit layer. Sensor-observed
points and committed route are separate; no rendering data returns to planning.
Dynamic hashed scenes accompany the CSV. Actual Editor acceptance compares true
box bounds, observed point locations and committed path coordinates with their
recorded scene source, along with control/reset/stale/disconnect behavior.
All failures and source snapshots remain. Do not change implementation files during
the final numerical suite: each subprocess must execute its recorded source closure.

The initial v1 detour stopped safely at t=72.3 s after 4.5 m of certified motion:
the next A* prefix could not be fully certified through an occlusion shadow. Its
map-only candidate selection failed to seek another viewpoint. The preserved
observed-case-0a4e8957c65e4124b57803f5242814cf includes all frames and clearance
evidence. The v2 implementation adds a local frontier fallback: prefer unvisited
grid neighbors whose whole motion passes the same certificate, then re-evaluate
the optimistic remaining path. Visited positions allow bounded backtracking.
No sensor, controller, clearance, timing, certificate-depth or acceptance gate changed.

V2's nominal flights, rejection cases and Unity replay passed their original checks,
but an additional continuous-FOV counterfactual exposed a sensor-model boundary:
using whole-box distance after a projected-overlap test let a hidden off-axis part
reduce eight pixel bounds even though foreground stairs occluded it in the current
FOV. See visibility-audit-d700c065826c44ff81d5a9abc8ed261b. The v2 numerical and
Unity records remain, but do not establish the final G5 gate. V3 replaces that
approximation with cone/box minimum-radius projection, so objects outside a pixel
or completely behind its first visible geometry cannot supply earlier range hints.
The new counterfactual and analytic clipping cases are explicit tests. Other sensor
specifications, maps, gains and acceptance limits remain unchanged. This is an ideal
volume-depth measurement model, not a claim that sparse ordinary point-depth rays
alone provide these whole-pixel guarantees.
An earlier logging failure (NumPy integer JSON encoding) is also retained; it was
fixed before the first v1 physical detour attempt.
