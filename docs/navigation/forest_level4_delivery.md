# Level 4 forest patrol

_PASS, 2026-10-21. Specification and gates frozen before physical runs._

Both fresh formal Python flights pass three ordered hover inspections, return to
the launch point and complete landing contact dwell plus motor decay. The nine
irregular trees / 36 solid trunk-canopy boxes are shared by sensing, auditing
and Unity rendering. Python remains the sole plant and clock authority.

The targets are H=(-3,-3,2.5), 1=(-3,1,2.5), 2=(1,1,2.5),
3=(1,-3,2.5), then H, in ENU metres. Each requires a continuous additional
3 s dwell within 0.03 m / 0.02 m/s from accepted observations, after the inherited
navigator goal-dwell gate. No image capture or semantic inspection is claimed.

[Protocol](forest_level4_protocol.md);
[exact specification](../../configs/autonomy/forest_level4.json).
Specification SHA-256: `68da2b08913b07f08b9dd8fe9d028b2b6cbc91e649913a8463ff382b87af8eda`.

## Physical results

| Feedback | Recorded time (s) | Local segments | Cumulative reference (m) | Max tracking (m) | Min obstacle clearance (m) |
| --- | --- | --- | --- | --- | --- |
| estimated | 345.641 | 18 | 16.707107 | 0.051174 | 1.286307 |
| truth | 345.561 | 18 | 16.707107 | 0.051174 | 1.286307 |

Recorded time is committed interval count times 1 ms. The separate configured
task budget remains 450 s. Across both flights, **691,202**
continuous physical intervals pass. Maximum tracking error is
**0.051174092 m** and minimum obstacle surface clearance
is **1.286306647 m**. No speed, gain, tracking,
clearance, path-length, time or estimator limit was relaxed.

| Feedback | Target | Independently audited dwell (s) | Max physical target error (m) | Max physical speed (m/s) |
| --- | --- | --- | --- | --- |
| estimated | inspection-1 | 95.81–98.81 | 0.010740 | 0.003818 |
| estimated | inspection-2 | 178.66–181.66 | 0.013548 | 0.004504 |
| estimated | inspection-3 | 246.66–249.66 | 0.010740 | 0.003818 |
| estimated | home | 314.66–317.66 | 0.010740 | 0.003818 |
| truth | inspection-1 | 95.81–98.81 | 0.010740 | 0.003818 |
| truth | inspection-2 | 178.66–181.66 | 0.013548 | 0.004504 |
| truth | inspection-3 | 246.66–249.66 | 0.010740 | 0.003818 |
| truth | home | 314.66–317.66 | 0.010740 | 0.003818 |

Each dwell is independently reconstructed from >=301 consecutive accepted
100 Hz samples, and >=3,001 formal 1 ms physical states satisfy the same
tolerances. Target order, certified segment goal endpoints, full map voxel
reconstruction, cumulative path budget, inherited FSM transitions and landing
after home dwell all pass. Both terminal states have ground contact and stopped
rotors; neither finishes at the third inspection point.

The patrol extension changes the goal only after successful dwell. It retains
the observed map, certificates, committed route, clock and cumulative budget.
Only leg-local visit hysteresis and goal-local search/settle bookkeeping reset,
allowing measured corridors to be revisited. The extracted single-goal landing
hook preserves the original mission behavior; the plant, control laws, estimator
and sensor generation are unchanged.

## Unity and recorded plot

Actual Unity 6000.3.15f1 Play Mode passes **10,507**
forest/world frames and 501 fixtures. Every displayed target, phase, count and
label matches the source scene; all three inspection dwells, return home,
landing and COMPLETE were observed. Native-coordinate/time/geometry comparison,
play/pause/reset acknowledgements, stale/disconnect pose hold, natural/audit
layers and absence of Unity physics pass. Owned Editor/relay sessions are stopped.

Maximum displayed position error is 3.65114793e-06 m
including historical fixtures; maximum world geometry error is
6.71386719e-07 m. Patrol, terminal and audit
screenshots were visually inspected. Camera occlusion by solid canopies is
retained; the plot uses actual CSV coordinates without fitting or smoothing.

![Recorded patrol](../../results/autonomy/forest_level4/figures-16c1a371a35846dd8f200ce822375018/forest-level4-patrol.png)

## Validation and retained evidence

**45 focused tests** (43 before flight and two auditor regressions), Ruff and managed viewer checks (501 records / six axis
cases) pass. Stationary sensor probes predict 18 short segments / 16.707107 m,
but are geometry-only preflight and do not count as physical acceptance.
The numerical/config/viewer files remain unchanged from the physical flight
freeze. The revised acceptance closure of **126 files** and targeted
test hashes remain unchanged from the corrected audit through Unity acceptance
and delivery. Plot libraries are isolated from the simulation runtime.

- [Acceptance report](../../results/autonomy/forest_level4_acceptance.json)
- [Frozen two-flight manifest](../../results/autonomy/forest_level4/audit-recovery-ccbf68a5cbb64a7a956a37743ff7dbdc/manifest.json)
- [Validation logs](../../results/autonomy/forest_level4/validation-0429f16053de49818200db149b4bf55d/validation.json)
- [Stationary preflight](../../results/autonomy/forest_level4/preflight-42b97b78929d4f949622c49509bfd761/probe.json)
- [Actual Unity comparison](../../results/autonomy/unity-acceptance-145e99b5c8594bf78d8ca1a84af6f692/comparison.json)
- [Plot provenance](../../results/autonomy/forest_level4/figures-16c1a371a35846dd8f200ce822375018/provenance.json), PNG and SVG beside it
- [Delivery archive index](../../results/autonomy/forest_level4/delivery-26e1b885cda84b63aee30b474018c46a/artifacts.json)

The delivery archives retain the original flight source.zip, targeted tests,
separate presentation source, final records, screenshots and hashes. The initial
auditor incorrectly selected the 50 Hz display export for a 1 ms sample-count
gate. Its FAILED suite is preserved. Corrected auditing reads the already-hashed
full-rate samples.csv, with unchanged 3,001-state and physical tolerance gates.
Only tools/audit_patrol.py changes in the frozen closure; both physical numerical
sources/config/viewer identities match the originals. The two completed physical
flights are reused without rerunning dynamics. See the closure-proof.json archive.
All prior
scene evidence remains preserved. No commit or push was performed.

## Reproduce or replay

From `E:\deepseekworks\QuadControl-Lab-v2-autonomy`:

```powershell
# Fresh formal flights:
.venv\Scripts\python.exe -m navigation.patrol
.venv\Scripts\python.exe -m navigation.patrol --estimated
.venv\Scripts\python.exe -m tools.accept_patrol

# Replay the existing accepted estimated recording in the open viewer:
tools\run_viewer.ps1 -Source "E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\forest_level4\acceptance-6b17d1f9cfe24f19837f96dc179c41b5\estimated\patrol-case-70a5bead68954ecbae00e22005c8347f\estimated-nav-fa364a5b0fb24f8b9a8cce9ed9177572\trajectory.csv"
```

Open `unity/QuadControlViewer` in Play Mode, then Connect Python / Play.
Run one relay at a time. Automated actual Editor acceptance:
`python -m tools.accept_viewer --source <absolute-csv> --complete-mission`.

## Remaining scope

This completes the agreed Level 1–4 forest development progression. Static
geometry, fixed altitude, ideal IMU/position-yaw aiding, known zero biases and
ideal support-plane-filtered finite-FOV volume depth remain explicit assumptions.

Independent Phase 7 is next under the original plan: 20 independent tasks for
each truth/estimated by known/observed-map combination, 80 total. It is
**not started**, and these development flights do not count. Realistic GPS,
IMU/depth errors, photographic inspection, dynamic obstacles and real flight
require separate work.
