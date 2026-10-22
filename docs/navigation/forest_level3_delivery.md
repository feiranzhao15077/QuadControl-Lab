# Level 3 forest challenges

_PASS delivered 2026-10-21; catalog and flight gates frozen 2026-10-20._

Level 3 passes six fresh formal Python flights across three scenes, with truth
and estimated feedback separately. The existing plant, controller, estimator,
sensor model, planner and mission FSM retain their inherited numerical behavior.
Python remains the sole plant/time authority; Unity displays committed records.

| Scene | Seed | Shared solids | Purpose |
| --- | --- | --- | --- |
| slalom | 2026102003 | 10 trees / 40 boxes | Opposing lateral turns |
| dead_end | 2026102004 | 11 trees / 44 boxes | Enter a local cul-de-sac, retreat and go around |
| sealed | 2026102005 | 48 trees / 192 boxes | Reject unavailable progress, hover and terminate FAILED |

Exact geometry and gates are frozen in
[forest_level3_protocol.md](forest_level3_protocol.md) and
[forest_level3.json](../../configs/autonomy/forest_level3.json).
Catalog SHA-256: `2f5c18b33fcf660edad1a7c5f3cc53a4fc070a39c541df9a025e41fb9616c692`.

## Physical results

| Scene | Feedback | Mission result | Time (s) | Segments | Reference (m) | Max tracking (m) | Min clearance (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| slalom | estimated | COMPLETED | 271.491 | 14 | 13.414214 | 0.036408 | 1.419435 |
| slalom | truth | COMPLETED | 271.411 | 14 | 13.414214 | 0.036409 | 1.419435 |
| dead_end | estimated | COMPLETED | 332.841 | 19 | 17.121320 | 0.050622 | 1.267234 |
| dead_end | truth | COMPLETED | 332.761 | 19 | 17.121320 | 0.050622 | 1.267234 |
| sealed | estimated | FAILED (expected) | 39.201 | 0 | 0.000000 | 0.003917 | 2.255388 |
| sealed | truth | FAILED (expected) | 39.201 | 0 | 0.000000 | 0.003918 | 2.255388 |

Both slalom runs execute 14 certified local segments and five heading changes
over 30 degrees, passing positive y then negative y. Both dead-end runs execute
19 segments, enter the cul-de-sac, retreat past the frozen x gate, detour outside
and complete landing contact and motor decay. Features come from committed
reference points and the formal plant record.

All **1,286,906** one-millisecond swept intervals pass independent audit. Overall
maximum tracking error is **0.050622407 m**, and minimum obstacle surface clearance
is **1.267234183 m**. No inherited speed, clearance, path-length, tracking or time
limit was relaxed. Reference speed remains 0.15 m/s, with short rest-to-rest legs
and scan/hover dwell; these flights do not establish faster transit.

The sealed scene records three failed scans and NO_CERTIFIED_PROGRESS at 34.2 s.
Both arms execute zero cruise segments, meet the low-speed dwell by 34.7 s,
and terminate at 39.201 s after the existing stop curve and hover hold. Stop
displacement is approximately 0.0000194 m because the vehicle was already
hovering at rejection. This is **not new braking-from-motion evidence**.
The mission remains FAILED; the suite passes its expected response. The simulation
ends hovering without automatic landing/disarm.

## Actual Unity acceptance

Actual Unity 6000.3.15f1 Play Mode passes completed slalom and failed sealed replay,
matching **8,268 + 1,209 = 9,477** forest/world frames. Each session also checks all
501 bundled fixtures, source CSV hashes, acknowledged play/pause/reset, stale and
disconnected pose hold, and natural/audit layers without advancing source time.
Both runs have PASS verdicts and no orchestration errors; owned sessions and
relays are stopped.

Maximum displayed position error is 3.651148e-6 m including historical fixtures;
maximum shared geometry error is 7.095337e-7 m. Six natural flight/terminal/audit
screenshots were visually inspected. Sealed terminal shows
`MISSION FAILED / replay complete`, 39.201 s and zero displayed velocity.
Natural trunks/canopies can occlude the body from this camera; the plot below
shows recorded positions directly, without route smoothing or fitting.

![Recorded estimated-feedback trajectories](../../results/autonomy/forest_level3/figures-b386205035014d39a46948685a85f875/forest-level3-trajectories.png)

## Validation and retained artifacts

The preflight stationary sensor probes are geometry checks only, excluded from
the physical flight count. **37 focused tests**, Ruff, and the managed viewer
check (501 records / six axis cases) pass. The numerical/config/viewer closure of
**121 files** is unchanged from the physical suite through all four Unity replay
run manifests and final delivery. Plotting uses an isolated presentation library
directory and does not change the frozen simulation environment.

- [Acceptance report](../../results/autonomy/forest_level3_acceptance.json)
- [Six-flight source manifest](../../results/autonomy/forest_level3/acceptance-5e29921079644bf19d9898dcfab7a6eb/manifest.json)
- [Validation logs](../../results/autonomy/forest_level3/validation-a059e2d39e2b4c5da5099df658a938c8/validation.json)
- [Stationary preflight](../../results/autonomy/forest_level3/preflight-26b9b478625c4f7c860f6aa777b5c59a/probe.json)
- [Slalom Unity comparison](../../results/autonomy/unity-acceptance-72fc43f1f20f4f3d896461a6c1478f2f/comparison.json)
- [Sealed Unity comparison](../../results/autonomy/unity-acceptance-36482dc477c04dc597e2251474caa030/comparison.json)
- [Plot provenance](../../results/autonomy/forest_level3/figures-b386205035014d39a46948685a85f875/provenance.json), PNG and editable SVG in the same folder
- [Delivery archive index](../../results/autonomy/forest_level3/delivery-45b670d64ce640caa1409627b7d6efa1/artifacts.json)

The delivery directory retains the original physical source.zip, targeted test
sources, separate presentation producer, final records and their hashes.
All earlier Level 1/2 records and rejected Level 2 v1 development runs remain
preserved. No commit or push was performed.

## Run and replay

From `E:\deepseekworks\QuadControl-Lab-v2-autonomy`:

```powershell
.venv\Scripts\python.exe -m navigation.forest_challenge --scenario slalom --estimated
.venv\Scripts\python.exe -m navigation.forest_challenge --scenario dead_end --estimated
.venv\Scripts\python.exe -m navigation.forest_challenge --scenario sealed --estimated
.venv\Scripts\python.exe -m tools.accept_forest_challenge
```

The commands above create fresh runs. For the existing accepted recordings,
open `unity/QuadControlViewer` in Play Mode and connect to a relay:

```powershell
tools\run_viewer.ps1 -Source "E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\forest_level3\acceptance-5e29921079644bf19d9898dcfab7a6eb\slalom-estimated\forest3-case-fc4bb3b0e5fd415b859e2cb413274b0e\estimated-nav-f4b2dc715e0c4755bde1192a40743aa0\trajectory.csv"
# Alternatively, replay the expected failed task:
tools\run_viewer.ps1 -Source "E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\forest_level3\acceptance-5e29921079644bf19d9898dcfab7a6eb\sealed-estimated\forest3-case-06b8529e74ac43fa92a98ee03c2c9363\estimated-nav-9b305dbc17da496bb37ecbcfc151a373\trajectory.csv"
```

Run one relay at a time. Use Connect Python / Play in the viewer.
Automated Editor acceptance uses `python -m tools.accept_viewer --source <csv>
--complete-mission` for slalom or `--failed-mission` for sealed.

## Scope and next gate

These are three frozen development scenes in a 20 x 20 x 6 m world with shared
solid boxes, fixed 2.5 m cruise, known flat ground, ideal IMU and position/yaw
aiding, and ideal support-plane-filtered finite-FOV volume depth. They do not
establish realistic GPS, IMU/depth noise, dynamic obstacles or real flight.

Level 4 multipoint inspection with return and landing is next. Independent
Phase 7 remains **not started**: 20 independent tasks for each truth/estimated
by known/observed-map combination, 80 total. Level 3 does not count toward it.

Report correction (2026-10-21): the table now uses recorded physical interval count
times 1 ms. The prior table incorrectly used the 450 s configured task budget.
Original source flights, audits and plot are unchanged; prior report copies and
correction provenance are retained in `results/autonomy/forest_level3/report-correction-e496040812b74cd88c9d4eb07f47f2f1`.
