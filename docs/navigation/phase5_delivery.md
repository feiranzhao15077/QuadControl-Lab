# Phase 5 sensor-observed map navigation delivery

G5 passed under the frozen v3 protocol on 2026-10-19. The consolidated
results/autonomy/phase5_acceptance.json indexes the completed gate evidence.
This increment starts at a stationary hover on the z=2.5 m cruise plane and ends
with goal hover. It does not yet connect unknown-map takeoff/landing, arbitrary
in-flight fail-safe behavior, dynamic obstacles or independent Phase 7 acceptance.

The navigator receives finite-FOV measurement packets and the same localization
observation already accepted at the controller boundary. It receives neither the
world/sensor owner nor the full case geometry. Its configuration is explicitly
sanitized: bounds, goal, sensor calibration and navigation limits only. Depth
packets carry timestamp, scheduler sample index, view identity, 96 center ranges,
hit flags and whole-pixel free-radius bounds. True pose and obstacle identities
exist only in separate privileged audit logs. In ESTIMATED mode, position, velocity
and attitude come from the unchanged Phase 3 aided inertial estimator. Its ideal
truth-derived position/heading measurement models remain explicit.

```mermaid
flowchart LR
    accTitle: Sensor-observed mapping with independent truth audit
    accDescr: Only the sensor generator and independent collision audit receive the full truth world. The navigator receives sensor ranges and accepted localization, certifies a short segment, and supplies references to the existing physical controller loop.
    truth["Truth world / committed body state"] --> sensor["Finite-FOV volume-depth generator"]
    sensor --> packet["Depth packet / no world pose or box identity"]
    packet --> map["Observed occupancy + free-space evidence"]
    localization["Accepted truth benchmark or ESTIMATED observation"] --> map
    map --> candidate["Optimistic A* / unvisited frontier"]
    candidate --> certificate["Whole swept-volume certificate"]
    certificate --> reference["Short quintic reference / stop and scan"]
    reference --> control["Existing control + allocator + rotor model"]
    control --> plant["Formal RK4 plant"]
    plant --> truth
    truth --> audit["Independent continuous collision audit"]
    truth --> viewer["Unity audit layer / no planning feedback"]
    map --> viewer
```

The ideal scanner exposes one 120掳脳120掳 view every 0.05 s, cycling through six
calibrated directions. Maximum range is 4 m. Bootstrap derives a bounded free
sphere from six sequential exposures and bounded pose spread. The only initial
geometric prior is a valid collision-free enclosing vehicle sphere, verified by
independent audit; no large free launch-area map is supplied.

The ideal scanner is located at the body origin. Vehicle self-occlusion, physical
gimbal travel/settling, pixel integration time and depth noise are not modeled.
These sequential calibration views are a simulation assumption, not a hardware
rate or mounting recommendation.

This is an ideal volume-depth model. Sparse center rays alone cannot prove that
space between rays is empty. The additional whole-pixel bound minimizes distance
over an obstacle box intersected with that actual pixel cone. The original Python
implementation enumerates analytic face, edge and vertex projection candidates
in 3D, with a pessimistic 1 碌m arithmetic guard. Projected bounding rectangles are
used only to prune irrelevant queries. No optimizer package or ROS stack is added.

Occupied 0.25 m voxels are reconstructed from center-ray endpoints and accepted
localization. Their relevant columns block the fixed cruise plane conservatively.
Candidate paths may cross unknown space; executable segments may not. Every
<=1 m motion requires a certificate for the full 1.20 m inflated swept sphere,
combining prior certificates and measured free frusta. Query projection includes
the frozen 0.05 m / 1掳 localization uncertainty budgets. Adaptive subdivision
rejects unresolved regions instead of treating unknown cells as free. If the A*
prefix cannot be certified, an unvisited certified neighboring viewpoint is tried;
bounded backtracking is allowed. No fallback reads the complete obstacle map.

After each short segment the plant holds at least 3 s, with a 0.5 s low-speed/error
dwell. The next plan uses updated observations. Planning deadlines, settle timeouts,
reference length and total mission time are frozen. The 0.50 m braking reserve
comes from the nominal controlled-stop development profile validated in Phase 4;
it is not an arbitrary-fault emergency-stop guarantee. All physical motion still
uses the original outer/inner controllers, allocator, rotor dynamics and RK4.
Every committed 1 ms numerical interval is checked independently against full
truth geometry with the existing dense-curve swept-sphere audit.

Independent log reconstruction recomputes each newly occupied voxel from its
recorded ranges, calibration and accepted pose. It checks source/timestamp/index
provenance, final map counts and no plant commit after a rejected input. Hidden-map
twins test that identical visible data and localization yield identical initial
map/decision. A second continuous-FOV counterfactual covers a completely occluded
off-axis obstacle, including whole-pixel bounds. Subpixel objects between center
rays are also tested. These are explicit information-boundary checks, not a claim
that a hardcoded zero-access counter proves isolation.

The failed v1 detour correctly refused an uncertified occlusion shadow, but lacked
another viewpoint candidate. V2 added the certified frontier policy. Its four
nominal flights, both feedback arms' rejection cases and Unity replay passed their
then-current checks. An additional visibility audit nevertheless found the old
whole-box radial approximation could depend on hidden off-axis geometry. V3 fixes
the pixel-cone clipping calculation. All v1/v2 records remain, and their nominal
PASS records are not promoted to the final G5 gate. Sensor rates/FOV/range, gains,
clearance, tracking and deadline thresholds were not relaxed. An earlier NumPy
integer logging error and its failed run are retained as well.

Each final numerical case runs in its own Python process. The acceptance runner
compares numerical source fingerprints to its initial archive and checks unchanged
files again at the end. Completed results are reused only when their numerical
closure and complete protocol match. The final v3 suite does not reuse older
measurement-model results. All prior frozen scientific experiments are preserved;
only short truth/estimated numerical regressions are executed.

Reproduce from E:\deepseekworks\QuadControl-Lab-v2-autonomy in PowerShell:

```powershell
.\.venv\Scripts\python.exe -m navigation.unknown --scenario observed_detour
.\.venv\Scripts\python.exe -m navigation.unknown --scenario occluded_pair --estimated
.\.venv\Scripts\python.exe -m navigation.unknown --scenario depth_stale --estimated
.\.venv\Scripts\python.exe -m tools.accept_observed_map
```

Every invocation creates new identities. The full suite runs both feedback arms,
both reachable maps, stale-depth/planning-timeout/enclosed-start rejection cases,
a deterministic estimated-prefix repeat, short legacy regressions and independent
map reconstruction. A FAILED individual fault manifest is the expected outcome
when its rejection audit passes; it is not hidden or relabeled as a successful flight.

The consolidated report gives the completed estimated recording for replay:

```powershell
.\tools\run_viewer.ps1 -Source '<completed trajectory.csv from the report>' -Duration 360
.\.venv\Scripts\python.exe -m tools.accept_viewer --source '<the same trajectory.csv>'
```

Open E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer in Unity
6000.3.15f1, enter Assets/Scenes/Viewer.unity Play Mode, select Connect Python on
port 5057, then Play. Red boxes and their envelopes are the labeled truth-audit
layer. Blue cubes show up to 128 representative sensor-derived voxel centers near
the cruise plane, while the label reports the full observed count. Amber is the
certified committed path and green the physical trajectory. The navigator never
receives this display payload. Dynamic scenes are recorded in scenes.jsonl and
selected by each CSV record's hash; missing or mismatched identities fail loading.
The display reuses static geometry and point objects as the observed map updates.

Scope remains static small development maps, a fixed cruise plane, ideal calibrated
volume-depth exposures, known-zero-bias IMU and ideal position/heading aiding. This
is not unaided inertial navigation, independent real localization, ordinary sparse
depth hardware certification, or a real-flight safety/stability guarantee. Host
planning budgets are measured while the offline fixed-step simulation waits; no
hardware real-time latency guarantee follows. Phase 6 connects full missions and
validated fault responses. Phase 7 still requires independent acceptance tasks.
No commit or push was performed.


| Case | Feedback | Duration (s) | Max tracking error (m) | Clearance lower bound (m) | Replans |
| --- | --- | ---: | ---: | ---: | ---: |
| observed_detour | IDEAL_BENCHMARK | 148.201 | 0.036407 | 1.349999 | 9 |
| occluded_pair | IDEAL_BENCHMARK | 179.201 | 0.036407 | 1.349999 | 11 |
| observed_detour | ESTIMATED | 148.201 | 0.036407 | 1.349999 | 9 |
| occluded_pair | ESTIMATED | 179.201 | 0.036407 | 1.349999 | 11 |

All four nominal flights passed. All 654804 continuous numerical intervals passed the independent audit; minimum surface clearance lower bound was 1.349999 m against 0.25 m. Maximum tracking error was 0.036407 m against 0.10 m. Three rejection types passed in both feedback arms, with an extra identical estimated-prefix repeat. Rejections occurred before the next plant commit; every occupied voxel reconstructed from recorded measurement/accepted-pose data.

The IDEAL_BENCHMARK occluded-pair run first saw the hidden obstacle at 23.100 s after 1.187017 m translation, with 2 route changes after new observations.

The ESTIMATED occluded-pair run first saw the hidden obstacle at 23.100 s after 1.187017 m translation, with 2 route changes after new observations.

Actual Unity 6000.3.15f1 passed 501 historical fixtures and 2799 final-v3 observed-map observations, with 464 scene identities and 2577 frames carrying observed voxel centers. Maximum geometry error was 1.192093e-08 m. Controls, reset, stale/disconnect hold and physical-authority labeling passed without runtime errors. The screenshot was inspected and bound to the final CSV SHA-256.

Numerical suite: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase5\acceptance-88a13cacf6e04c62956a58bab97a378c\manifest.json

Unity evidence: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\unity-acceptance-8c6811b1f3dd4a02ace479730333543b

Final source and targeted tests: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase5\delivery-7794b588da6c4d52893469431899c9da

Completed estimated replay: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase5\acceptance-88a13cacf6e04c62956a58bab97a378c\job-05-observed_detour\observed-case-a398328b3bc648ed9f0b59a7f2f489fd\estimated-nav-d3fd8ead7aab4bd09aab47debed47067\trajectory.csv
