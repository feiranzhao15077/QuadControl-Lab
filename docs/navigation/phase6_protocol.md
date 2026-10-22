# Phase 6 mission and fault-response protocol

Frozen before physical runs: `configs/autonomy/phase6_mission.json`. Its SHA and
complete source closure accompany each run. Earlier phase protocols remain pinned.

Python retains the formal plant, 1 ms RK4 integration, rotor dynamics, compliant
ground and unchanged controller gains. Both explicit feedback arms must complete
READY → TAKEOFF → HOVER → REPLAN/NAVIGATE/HOVER → LAND → COMPLETED. Completion needs
accepted-localization touchdown dwell, disarming and modeled motor decay, followed
by independent truth/contact/rotor audit. No successful goal hover alone completes
the mission.

The full observed-map detour uses the frozen Phase 5 tower, start (-3,0), goal (3,0)
and 2.5 m cruise plane. Maximum mission time is 450 s. Reference speed remains
0.15 m/s; actual speed 0.25 m/s; maximum tracking error 0.10 m; clearance 0.25 m;
tilt 15°; touchdown speed 0.15 m/s; pad penetration 0.01 m. Earlier estimator,
arrival, saturation and reference derivative limits remain unchanged.

For ground operations the sensor has a **new explicit source**:
SIMULATED_SUPPORT_PLANE_FILTERED_VOLUME_DEPTH. An ideal semantic filter removes
only the already-known flat support plane at z=0, retaining all obstacle boxes,
including floor-touching geometry. Below-ground certificate volume is a declared
ground-contact exception. This is an ideal segmentation assumption, not the raw
Phase 5 depth model or a hardware capability. No obstacle identities or truth pose
enter navigator packets. The complete radius-1.20 m takeoff and landing capsules
must pass the same whole-volume depth certificate, with localization margin and a
2 s planning deadline, before arming/descending. The ground exception never
removes an obstacle. Ground truth is confined to sensor generation and independent
collision audit.

Fault cases are frozen separately from nominal success:

| Fault | Injection | Required response |
| --- | --- | --- |
| Depth stale | First navigation segment +3 s; timestamp minus 0.15 s | Reject packet; stop inside previously certified corridor, verify hover, mark FAILED |
| Mission command disconnect | Heartbeat dropout at first navigation +3 s; period 0.10 s, lease 0.30 s | Same certified stop and FAILED; this is a simulated command session, not viewer telemetry |
| Planner timeout | Zero budget at first cruise planning attempt | Certified stationary hover then FAILED |
| No feasible route | Four sealed walls at inner x/y=±3 m, exterior goal (5,0,2.5) | Three failed scan cycles; certified hover then FAILED |
| Controller saturation | First navigation +3 s; explicit +2 m/s² vertical acceleration reference stress input | Observe actual controller limit flags for 0.20 s; terminate before next control/plant commit |
| Stale localization | Estimated arm only, first navigation +3 s; observation timestamp minus 0.10 s | Consumer rejects; FAILED and terminate before next commit; no truth fallback |

The stop is a 2 s quintic Bezier reference preserving p/v/a at its beginning and
ending with zero v/a. All six control points must lie inside the previously
certified reference segment, so its entire curve inherits that certificate. If
this cannot be established, terminate the numerical experiment. The independent
plant audit requires displacement ≤0.50 m from fault detection, speed ≤0.02 m/s
for 0.50 s by 5 s, and unchanged continuous clearance. Hold for 3 s after the stop,
then FAILED. Accepted estimates drive the response; actual truth only assesses it.

Saturation and invalid-localization termination establish rejection semantics,
not a physical emergency landing capability. Fault responses never resume the
mission, teleport the vehicle, substitute truth or claim successful completion.
Every failure records time/index, source, last accepted observation, policy and
available controller/planning context. All failed runs remain on disk. Independent
Phase 7 acceptance and real flight remain outside this development gate.

## V2 fixture correction and evidence reuse

V1's tight room (inner walls ±1.6 m) was safely rejected at t=1 s, before arming,
because finite angular bins could not certify the complete takeoff capsule. Both
feedback runs remain preserved, and the v1 suite remains FAILED. This does not
validate the intended cruise no-path branch.

V2 freezes a larger sealed room, retaining the same wall height, every sensing,
clearance, controller, stopping and timing limit, and the NO_CERTIFIED_PROGRESS
expectation. A stationary sensor-only check must prove both takeoff admission and
NO_PATH in the cruise observed map before the two physical reruns.

Unchanged cases may reuse original recordings only if their entire numerical
source closure and every consumed protocol input are identical. For cases other
than no_path, only protocol_id/revision_reason metadata and the unconsumed
no_path_world field may differ. Original execution protocol/source archives and
manifest hashes remain attached; final reports mark each reused result. This
development-evidence reuse does not replace Phase 7 independent scenarios.
