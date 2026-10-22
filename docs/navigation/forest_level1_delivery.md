# Level 1 sparse forest

Status: **Level 1 development gate PASS**, 2026-10-20.

This implements the agreed first difficulty level: irregular sparse trees, wide
gaps, flat ground, two clearings, one crossing and full landing. Later difficulty
levels and Phase 7 independent tasks are separate increments.

| Scene property | Frozen value |
| --- | --- |
| World bounds | (-10,-10,0) to (10,10,6) m |
| Trees | 7 irregular centers; deterministic seed 2026101901 |
| Shared tree solids | 7 trunks + 21 tiered canopy boxes |
| Cruise start / goal | (-3,0,2.5) to (3,0,2.5) m |
| Clearing radius | 1.5 m |
| Reference / actual speed limits | 0.15 / 0.25 m/s |
| Maximum tracking / minimum surface clearance | 0.10 / 0.25 m |
| Feedback modes | IDEAL_BENCHMARK and ESTIMATED |

The middle tree obstructs the direct route. An independently checked wide detour
exists. Other trees make the scene irregular while keeping this first crossing
simple. Tree trunks and canopies are intentionally simplified solid boxes; the
renderer, finite-FOV sensor and continuous collision audit share those exact bounds.
There are no hidden decorative branches or foliage volumes.

Natural view starts with audit overlays hidden. The green trace always represents
recorded committed Python states. **Debug layers** toggles observed voxel centers,
certified reference segments and inflated safety bounds. **Follow / overview**
changes the camera only. Ground patterns, circles and H/+ symbols are surface paint
on the known flat support plane. Neither display toggle sends flight commands.

The navigator receives accepted localization and sensor packets. Complete tree
geometry and scene styling stay in the composition/display/audit owners. Ideal
support-plane-filtered volume depth and ideal aiding remain explicit assumptions.
Physics, controllers, gains and the Phase 6 flight/landing gates are unchanged.

## Run

```powershell
Set-Location E:\deepseekworks\QuadControl-Lab-v2-autonomy
.venv\Scripts\python.exe -m navigation.forest --estimated
.venv\Scripts\python.exe -m tools.accept_forest
.venv\Scripts\python.exe -m tools.accept_viewer --source <absolute-trajectory.csv> --complete-mission
```

For interactive replay, open the existing Unity project
`E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer`, enter Play Mode,
run `tools/run_viewer.ps1 -Source <absolute-trajectory.csv>` and click **Connect
Python**, then **Play**. Default port is loopback 5057. This replays the recorded
physical run and does not create a second flight simulation in Unity.

Final source and acceptance identities are recorded below.

## Accepted result

| Feedback | Duration (s) | Max tracking (m) | Min obstacle clearance (m) | Local plans | Map revisions | Observed voxels |
| --- | --- | --- | --- | --- | --- | --- |
| IDEAL_BENCHMARK | 209.411 | 0.036409 | 1.413288 | 10 | 319 | 616 |
| ESTIMATED | 209.481 | 0.036408 | 1.413288 | 10 | 294 | 697 |

Both physical tasks completed ground contact and motor stop. All 418,892 physics intervals passed continuous collision audit. Surface clearance excludes the separately modeled support-plane contact. All occupied voxels were reconstructed independently from packets and accepted localization.

Focused validation: **27 tests passed** and new-module Ruff checks passed.
Actual Unity 6000.3.15f1 Editor Play Mode matched **5,605 forest frames**, all 28 box
bounds and material colors, the flat floor extent and two clearing centers. It
also passed 501 historical fixtures, full mission-state playback, acknowledged
controls, reset, stale/disconnect holds and natural/audit layer toggles. Maximum
world-geometry rendering error was 7.10e-7 m. The three forest screenshots were
visually inspected. The complete estimated task is shown at t=209.481 s, grounded
at (3,0,0.118) m. Debug draws up to 128 representative observed centers; the full
observed map remains in the logs and independent audit.

Numerical Python source and the forest spec remained frozen during both physical
flights. Unity presentation/acceptance changes were finalized before their separate
Editor run. That run's source archives match the final presentation files and its
source CSV SHA is bound in the consolidated report. Historical research runs were
not repeated; no automatic commit or push.

Artifacts:

- Consolidated report: `results/autonomy/forest_level1_acceptance.json`.
- Physical suite: `results/autonomy/forest_level1/acceptance-f88f30a93fa145978ff7afd0bf1601ba/manifest.json`.
- Unity evidence: `results/autonomy/unity-acceptance-bde2a7017d3e4467a9a81399c839d87d/`.
- Source/tests archive: `results/autonomy/forest_level1/delivery-3e997edf6ed84a59bb960fbe6173b13a/`.
- Frozen configuration: `configs/autonomy/forest_level1.json`.

Ready-to-copy interactive replay command:

```powershell
Set-Location E:\deepseekworks\QuadControl-Lab-v2-autonomy
.\tools\run_viewer.ps1 -Source "E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\forest_level1\acceptance-f88f30a93fa145978ff7afd0bf1601ba\estimated\forest-case-de3c8a2d8b454bbdabd99f6b89b8ea71\estimated-nav-84d08cda19d74c33af21f29b0177501b\trajectory.csv"
```

Open the existing Unity project and enter Play Mode, then Connect Python / Play.
Use Follow / overview for a closer aircraft view and Debug layers for perception
and safety geometry. First-level development consists of this one frozen map and
one flight per feedback arm; it is not a general forest-navigation reliability
claim or the independent Phase 7 dataset.
