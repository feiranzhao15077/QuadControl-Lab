# Level 2 clustered forest

_Level 2 development gate v2 PASS, 2026-10-20. Both physical arms and actual Unity acceptance passed._

---

The second agreed difficulty level adds mixed-density clusters and foreground
occlusion. Seventeen irregular trees share 68 solid trunk/canopy boxes between
the renderer, finite-FOV sensor and independent collision audit. Start and goal
are 10 m apart; both retain 1.5 m clearings on the known flat support plane.
The frozen coordinates, component identities and occlusion probe are recorded in
`configs/autonomy/forest_level2.json` and `forest_level2_protocol.md`.

| Comparison | Level 1 | Level 2 |
| --- | --- | --- |
| Trees / solids | 7 / 28 | 17 / 68 |
| Endpoint distance | 6 m | 10 m |
| Distribution | Sparse irregular trees | Several clusters, sparse gaps, isolated trees |
| Occlusion check | Inherited sensor tests | Frozen foreground/rear trunk and side-view reveal |
| Reference speed | 0.15 m/s | 0.15 m/s |
| Feedback / map | Truth and estimated / observed | Truth and estimated / observed |

Level selection is explicit; existing Level 1 calls keep their default behavior.
Only the forest specification and composition metadata vary. All Phase 6 v2 plant,
controller, estimator, sensor, braking, planning and flight gates remain unchanged.
Unity reads the level/tree count from authoritative scene metadata. Natural view,
Debug layers and Follow / overview remain display controls only.

## 🚀 Run and inspect

```powershell
Set-Location E:\deepseekworks\QuadControl-Lab-v2-autonomy
.venv\Scripts\python.exe -m navigation.forest --level 2 --estimated
.venv\Scripts\python.exe -m tools.accept_forest --level 2
.venv\Scripts\python.exe -m tools.accept_viewer --source <absolute-trajectory.csv> --complete-mission
```

For interactive replay, open the existing `unity/QuadControlViewer` project and
enter Play Mode. Run `tools/run_viewer.ps1 -Source <absolute-trajectory.csv>`, then
click Connect Python and Play. The green trail is recorded committed plant state.
Debug layers shows representative observed voxel centers, certified reference
segments and safety bounds. Full map updates remain in the evidence logs.

## 📋 Evidence and limits

The focused suite contains 31 tests, including the original Level 1 geometry,
mission safety, mapping and dynamic-scene checks. The Level 2 tests verify a
bounded detour, launch/landing capsule certificates from real scheduler-generated
packets, hidden-trunk packet invariance, side-view reveal and the absence of
complete geometry/cluster metadata at the estimated navigator boundary.

The first preflight probe did not align a thin trunk with pixel-center rays at the
declared reveal pose. Its failed check and draft spec are retained under
`results/autonomy/forest_level2/preflight-0401326a735b4fd5ac9d3b993af0dacd/`.
Only the probe viewpoint was corrected before physical flights; the forest solids
and all controller/sensor settings stayed unchanged. The corrected preflight suite
and Ruff passed; the managed viewer check passed 501 fixtures and six axis cases.

The first physical development attempt used v1. The southern edge and southeast
trees created a long occluded detour. The completed truth-reference prefix plus
even a straight remaining route exceeded the frozen 20 m budget (23.06 m at the
recorded abort). Both owned workers were stopped, and the source, packets, partial
trajectories and explicit `development-abort.json` remain in
`acceptance-ec1e5c98569a4a42aff640423d4d44b0`. This is an aborted, incomplete
development attempt; it is not counted as a completed failure-response trial.

Version 2 moves tree-05, tree-15 and tree-16 farther south and isolated tree-17
0.8 m west. A conservative 1.70 m inflated preflight bypass now checks that this
level has a broad route. It is an offline audit only and never enters navigation.
All original flight/task limits remain fixed. The intermediate spacing-test
failure and draft are retained in `validation-fc50379cd0c349fbb95383e2a9da53f4`;
the final v2 focused suite passed all 31 tests in
`validation-8911565c6ddd44eda7b4df341cfd057c`.

Acceptance covers one frozen development map and one fresh flight per feedback arm. It does
not establish general forest-navigation reliability or satisfy independent Phase 7.
Sensor conditions remain ideal, with known flat ground, fixed cruise height and
explicit support-plane filtering. No GPS degradation, realistic IMU/depth noise,
moving trees, Levels 3-4 or hardware flight is claimed.

## 📊 Accepted physical results

| Feedback | Duration (s) | Max tracking (m) | Min obstacle clearance (m) | Local plans | Map revisions | Observed voxels |
| --- | --- | --- | --- | --- | --- | --- |
| IDEAL_BENCHMARK | 263.461 | 0.051174 | 1.313684 | 15 | 666 | 1313 |
| ESTIMATED | 263.531 | 0.051174 | 1.313684 | 15 | 655 | 1500 |

Both arms complete contact dwell and motor stop with a 12.535534 m certified
reference path. Each records one observation-driven change of the remaining route
and one certified frontier move. All 526,992 physical intervals pass continuous
collision audit. Surface clearance excludes the separately audited support-plane
contact. The complete map is reconstructed from packets and accepted localization.
Numerical Python and the v2 spec stayed frozen throughout both flights.

The v2 suite is
`results/autonomy/forest_level2/acceptance-56722593ad684848b444465f0d90660e/manifest.json`.
It pins spec SHA `eb5119ef5f84ac940a6f4c7ba09d1654688471a138925c8e73d13aef1189535e`.
The geometry SHA is `eb769753df0b4c768aff8b7912ab6d2c8fce4ccb1c84e8afaf76d95ac75f9b81`.

Ready-to-copy replay command after opening the existing Unity project in Play Mode:

```powershell
Set-Location E:\deepseekworks\QuadControl-Lab-v2-autonomy
.\tools\run_viewer.ps1 -Source "E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\forest_level2\acceptance-56722593ad684848b444465f0d90660e\estimated\forest-case-2a666d5e286b451c95c21d353311c5bc\estimated-nav-9d94af33d9a8472ba5c1f151e9f2afed\trajectory.csv"
```

Then click Connect Python / Play. This replays the estimated-feedback physical
record, preserving its original source timestamps and state indices.

## 🖥️ Actual Unity and delivery

Unity 6000.3.15f1 Editor Play Mode passed 501 historical fixtures and matched 8,073
forest/world frames across 665 scene revisions. It checked all 68 bounds and
material colors, the 17-tree identity, floor extent and both clearing centers.
Maximum world-geometry rendering error was 6.89e-7 m. The source CSV SHA is checked
for every navigation frame. READY, TAKEOFF, HOVER, NAVIGATE, LAND and COMPLETED
were displayed. Pause/reset acknowledgements, stale/disconnect holds and both
natural/audit layer states passed without Unity collision physics.

The natural flight, grounded completion and audit screenshots were visually
inspected. Completion shows t=263.531 s, position (5,0,0.118) m and zero speed.
Debug shows at most 128 representative observed centers; the complete 1,500-voxel
estimated map is retained in the physical evidence and independently reconstructed.

The final numerical, configuration and presentation closure (119 files) matches
the physical source archive and both actual Unity replay source archives. The
original Phase 6 gains, reference speed, physics, estimator and sensor assumptions
were retained. No historical research suites were repeated; no commit or push.

Artifacts:

- Consolidated report: `results/autonomy/forest_level2_acceptance.json`
- Actual Unity: `results/autonomy/unity-acceptance-3ed0c6eb80c1420e98f8cb693e6f2f51/`
- Source/tests/validation archive: `results/autonomy/forest_level2/delivery-23f8eac1c86a4553a98c057281da5fad/`
- Frozen v2 protocol: `configs/autonomy/forest_level2.json`
- Frozen v1 and its incomplete attempt remain separately identified above

Levels 3-4 and the 80-task independent Phase 7 acceptance remain pending.
