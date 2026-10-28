# Certified recovery corrections regression protocol

## 🎯 Frozen scope — 2026-10-28

This is development regression after the failed
[independent trial](recovery_holdout_delivery.md), not a new independent holdout.
Keep all previous artifacts and the FAILED acceptance result. The new opt-in
implementation is `navigation/recovery_revision.py`; original numerical modules
and existing protocol configurations remain unchanged.

The northbound failure was reproduced from recorded depth and estimated poses:
three observed voxel columns at X=2.25–2.5 m, Y=-4.25–-3.5 m caused expanded-AABB
coarse search to mark (1,-5,2.5) blocked. At the same evidence, full Euclidean
swept-volume certification admitted candidate moves. Preserve the same 1.319812 m
coarse Euclidean inflation and mandatory final observed volume certificate.
Use the expanded box only as a broad-phase test, then exact segment-box Euclidean
distance. Occupancy/pose budgets and physical clearance gates do not change.

For a stop outside the old center-line certificate, retain the remaining original
rest-to-rest quintic deceleration only when it is already in its second half and
the remainder is positive and ≤2 s. De Casteljau splitting produces a C2 continuous
Bezier suffix whose whole control hull must remain in the existing certificate.
Otherwise refuse. Keep the original two-second stop whenever already admissible.

When an already validated primary-to-backup event arrives during a pre-existing
fault HOVER or LAND, retain the original failure and certified reference. Record
the secondary event, require a new stable scan window if still hovering, and never
revive the primary. Duplicate/terminal events still reject; lost backup or depth
still refuses before another control/physics commit.

## 🧪 Twelve tasks declared before flight

| Group | Count | Frozen variation / expectation |
| --- | ---: | --- |
| Previous three layouts × two loss times | 6 | Primary loss 40/57 s, original noise seeds; west/east and north/south geometry unchanged |
| First west/east task repeat | 1 | Exact complete physical-state SHA-256 equality |
| Prior fault at 35 s, then primary loss | 2 | Loss at 37.5 s in HOVER, or 43 s in LAND; preserve initial failure and land |
| Blocked descent | 1 | Declared low box under west/east endpoint (-4,-1); reject LAND |
| Depth loss at 44 s | 1 | Refuse before LAND |
| Backup loss at 50 s | 1 | Refuse during LAND, no contact claim |

The diagonal's invalid Y coordinates are explicitly corrected to start (5,1) and
goal (-5,-1) on the existing 0.5 m lattice. Regenerate that layout with the same
declared PCG64 recipe and scene seed before flight. Preserve the old invalid
configuration separately; do not round runtime inputs. The complete new solids,
seeds, times and expected outcomes are in
[`recovery_revision_v1.json`](../../configs/autonomy/recovery_revision_v1.json).

Keep all prior position precision, Q/R/P0/NIS, 150 ms aiding age, 24-view fresh
scan, command lease, 0.18 m/s reference, 0.25 m/s physical speed, 0.25 m clearance,
0.10 m tracking, 0.5 m/s² airborne acceleration, 0.05 m position estimate error,
0.5 m stop displacement, 5 s stop dwell deadline, touchdown/penetration/contact
and motor-stop gates. All original missions remain FAILED. Primary and backup
share IMU/ideal heading; depth and flat support plane remain ideal/known.

## 🔍 Evidence and execution

Before any physical run, validate all declared inputs and run targeted tests:
complete reference phase range, C2 continuity and control hull containment;
observed-corner false positive versus actual obstruction/unknown space;
normal/secondary/duplicate/terminal recovery events; unchanged numerical settings.
Freeze source/configs/protocol/audits/tests into a SHA-256 manifest and `source.zip`.
Execute all twelve tasks with three workers. Preserve every failure; no retry,
scene selection or gate change after results.

Independently reconstruct backup measurements/estimates, depth evidence and
published certificates, physical clearance/contact and rotor state. Re-evaluate
suffix polynomials against the original segment. Verify navigation occurred before
primary loss in every case, secondary event ordering/context, and unchanged
original failure. Four unchanged-layout cases and the repeat compare their first
30,000 physical intervals against the original failed holdout records. Compare
the repeat's full physical-state digest. Refusals are evidence outcomes, not landings.

Preselect `revision_2_57` for actual Unity failed-mission replay and complete
rendered video if its physical evidence passes. Rendering evidence is separate
from physical landing evidence. Used scenarios become regression fixtures;
future independent acceptance requires unused scenes.

```mermaid
flowchart LR
    accTitle: Certified recovery revision
    accDescr: Coarse Euclidean search still requires full measured volume certification; faults stop on admitted references, and a later source change preserves recovery.
    search[Euclidean coarse search] --> certify[Full observed certificate]
    certify --> fly[Python plant flight]
    fly --> stop[Admitted stop or deceleration suffix]
    stop --> land[Fresh scan and certified descent]
    source[Later validated backup switch] --> land
```

```powershell
.venv\Scripts\python.exe -m tools.accept_recovery_revision --workers 3 --output-root <new-root> --baseline-root <original-holdout-campaign>
```
