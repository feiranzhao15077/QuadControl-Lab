# Phase 4 known-map static avoidance delivery

G4 passed under the frozen v3 protocol on 2026-10-19. The consolidated
results/autonomy/phase4_acceptance.json indexes the exact evidence.
This development increment uses complete known geometry, not obstacle sensing or
unknown-map navigation. Phase 7 independent acceptance is still separate.

The original Python implementation adds authoritative ENU axis-aligned boxes,
conservative map inflation, deterministic three-dimensional A*, exact segment
checks, line-of-sight shortcutting and rest-to-rest quintic references. Corners
have zero velocity and acceleration and a six-second hold. This favors auditability
over route speed. Fast-Planner/EGO-Planner informed the architecture; no GPL code,
ROS installation or replacement flight controller was introduced. References and
source revisions are recorded in phase0_audit.md and phase4_protocol.md.

The enclosing sphere is 0.35 m. Planning inflation adds 0.25 m surface clearance,
0.10 m tracking error budget and 0.50 m controlled-braking reserve, totaling 1.20 m.
The displayed rotor discs, body and modeled feet fit inside that sphere. Planning
uses a 0.5 m lattice, six neighbors, a two-second deadline and 20000-expansion cap.
A shortcut is admitted only after the entire line passes an inflated-box test.
Every continuous reference segment, including takeoff/landing, is checked again.
The lattice/inflation can reject physically traversable paths; NO_PATH is a result
for this conservative planner and envelope, not a general continuous-space proof.

The existing formal plant and controller pipeline produce all flight motion.
The benchmark accepts a separately prepared mission without changing historical
default arithmetic. An independent observer wraps each original RK4 derivative
unchanged, then bounds the numerical continuous cubic's deviation from its endpoint
chord through its Bezier control hull. Exact chord/box distance minus that bound
and the enclosing sphere gives a conservative surface-clearance lower bound.
Every 1 ms committed interval is audited and recorded in clearance.csv; the 50 Hz
viewer trace is not the collision test. A violation terminates and preserves the
experiment. Obstacles do not supply invented contact forces or clamp the state.
The known ground retains the existing four-pad physical contact model.

Three frozen development maps run with both IDEAL_BENCHMARK and ESTIMATED feedback:
block_detour, wide_passage and overflight. The first includes actual takeoff and
landing; the others begin at a stationary hover. Separate controlled-braking
diagnostics run in both arms. The estimator, ideal simulated IMU/position/heading
aiding and source/freshness gates remain those of Phase 3. Unity always displays
committed PLANT_TRUTH body poses with the controller feedback source labeled.

Five preflight cases cover occupied goal, sealed wall, insufficient-width passage,
blocked door and exhausted planning deadline. All failed attempts are preserved;
no rejected preflight starts or arms the plant. The changed blocked-door map is a
static planning problem, not online replanning. Reference route repeats must be
identical. The short Phase 2 numerical regression retains its recorded state hash.

Version 1's initial truth braking attempt failed the 0.50 m reserve and five-second
stop deadline. Version 2 narrowed the operating speeds; distance passed but the
complete stop dwell was 16 ms late. Both protocols and failed experiments remain.
Version 3 selects the braking ramp duration analytically from the existing velocity,
acceleration and jerk bounds: 2.0 s deceleration after a 2.5 s acceleration ramp,
1 s cruise and 0.05 s reaction allowance. No gain, distance, clearance, tracking or
stop-deadline limit was relaxed. Normal route reference speed is 0.15 m/s, actual
speed gate 0.25 m/s and braking diagnostic reference speed 0.20 m/s. A faster
operating envelope has not passed this gate.

The numerical suite's initial source.zip is the canonical execution source snapshot:
Python kept its imported modules throughout the suite. Each run also records the
on-disk source at its start. During the suite, two nonphysical edits were made to
already loaded modules: correcting the braking diagnostic's display polyline and
retaining computed metrics on later exceptions. Those edits are present on disk
but are not attributed to the running Python process. The consolidated provenance
record distinguishes these snapshots; reproduction of the numerical evidence uses
the initial suite snapshot. The final viewer/display assertions are captured in
the delivery snapshot and actual Editor evidence.
The braking diagnostic's initial scene polyline used an unused lattice goal; the
display generator now ends that diagnostic polyline at its analytic stop. This
display-only repair did not rerun or replace the completed numerical evidence.
The obstacle mission polylines used for Unity acceptance are the actual planned
cruise routes; takeoff/landing references remain separately checked in Python.

Run from E:\deepseekworks\QuadControl-Lab-v2-autonomy in PowerShell:

```powershell
.\.venv\Scripts\python.exe -m navigation.known_map --scenario block_detour
.\.venv\Scripts\python.exe -m navigation.known_map --scenario block_detour --estimated
.\.venv\Scripts\python.exe -m navigation.known_map --scenario narrow_passage
.\.venv\Scripts\python.exe -m tools.accept_known_map
```

Each invocation creates a new identity and preserves previous evidence. The last
command runs the two feedback arms, three maps, two braking profiles, five rejection
cases, deterministic planning repeats and the numerical regression. The acceptance
report contains the exact completed estimated detour CSV path for replay:

```powershell
.\tools\run_viewer.ps1 -Source '<trajectory.csv path from the report>' -Duration 184
```

Open E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer in Unity
6000.3.15f1 and enter Assets/Scenes/Viewer.unity Play Mode. Select Connect Python
on port 5057, then Play. Amber shows the planned cruise route, green the physical
trajectory, solid boxes the authoritative obstacles, and wire boxes the planning
inflation. world.json is transported verbatim with its SHA-256; both replay loading
and the Unity display reject a geometry/hash mismatch. The actual Editor probe
compares rendered box bounds and planned route coordinates against that authority,
in addition to body position, attitude, time, UI controls and stale/disconnect holds.

The scope remains ideal aiding, known zero biases, stationary initial alignment,
static complete geometry, known ground and these small low-speed development maps.
The 0.50 m reserve validates the declared nominal stop profile; it is not an
emergency-stop guarantee under arbitrary faults or biased localization. Unknown-map
sensing, online replanning, dynamic obstacles, independent acceptance and real flight
remain later work. Frozen research results are unchanged. No commit or push is made.


| Case | Feedback | Maximum tracking error (m) | Clearance lower bound (m) | Result |
| --- | --- | ---: | ---: | --- |
| braking_reserve | IDEAL_BENCHMARK | 0.087132 | 3.649479 | PASS |
| block_detour | IDEAL_BENCHMARK | 0.013321 | 0.950000 | PASS |
| wide_passage | IDEAL_BENCHMARK | 0.001354 | 1.250000 | PASS |
| overflight | IDEAL_BENCHMARK | 0.003992 | 1.063342 | PASS |
| braking_reserve | ESTIMATED | 0.087132 | 3.649479 | PASS |
| block_detour | ESTIMATED | 0.013321 | 0.950000 | PASS |
| wide_passage | ESTIMATED | 0.001354 | 1.250000 | PASS |
| overflight | ESTIMATED | 0.003992 | 1.063342 | PASS |

All eight physical runs passed; six obstacle missions plus two braking diagnostics. All 737900 continuous numerical intervals passed, with zero collision/margin violations. Minimum obstacle surface clearance lower bound was 0.950000 m against 0.25 m. All five preflight rejections occurred without a plant start. The two braking displacements were 0.303490 m, 0.303489 m.

Actual Unity 6000.3.15f1 passed 501 historical fixtures and 2771 known-map estimated-navigation observations, including rendered box bounds and planned route coordinates. Maximum geometry error was 1.192093e-08 m. Play/pause/reset, trail reset and stale/disconnect pose hold passed without runtime errors. The t=90.020 s navigation screenshot was inspected.

Numerical evidence: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase4\acceptance-1158e846199a470ead86b20060762f6e\manifest.json

Unity evidence: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\unity-acceptance-0a2a1bc6e50e4d8ca105c8ccd5324ead

Canonical numerical source: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase4\acceptance-1158e846199a470ead86b20060762f6e\source.zip

Source provenance: E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase4\delivery-ab37f04380964720b06c44bcf46c4470\source_provenance.json
