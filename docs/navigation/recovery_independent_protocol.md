# Held-out forest recovery acceptance protocol

## 🎯 Predeclared scope — 2026-10-28

Freeze eleven cases before their first physical run. The three PCG64 scene seeds,
start/goal pairs, noise seeds and fault timing combinations have not been used to
develop the accepted recovery implementation. Pin that implementation and its
numerical dependencies to the published `2e7a7fb` state through byte-level SHA-256.
Only scenario composition and audit dispatch are new; no physical model change.

This is a finite held-out test within the existing generator family: 17 irregular
trees/68 static solids, deliberately open route strips, fixed 2.5 m cruise,
simulated precise positions/shared IMU/ideal heading-depth/known flat ground.
The generator's route strip is not passed to flight as a path or certificate.
No G7, statistical reliability, arbitrary-forest, real-sensor or real-flight claim.

| New layout | Start → goal XY m | Scene seed | Primary dropout s |
| --- | --- | ---: | --- |
| West/east | (-5.5,1.5) → (4.5,1.5) | 20261028311 | 38 / 53 |
| South/north | (-1.5,-5.5) → (-1.5,4.5) | 20261028312 | 38 / 53 |
| Diagonal | (5,-2) → (-4,1) | 20261028313 | 38 / 53 |

The six regular cases use primary noise seeds 20261028400–405 and backup seeds
20261028500–505. Repeat the first case exactly once. The remaining cases are:

| Case | Declared combination | Required outcome |
| --- | --- | --- |
| Secondary in HOVER | First fault at 35 s; primary loss at 37.8 s; unseen west/east layout; seeds 410/510 | Preserve original fault, new stable scan, land |
| Secondary in LAND | First fault at 35.5 s; primary loss at 44.7 s; unseen diagonal layout; seeds 411/511 | Preserve descent reference and original fault, land |
| Depth loss | Unseen south/north; primary loss 38 s; depth loss 42 s; seeds 412/512 | Refuse before LAND and before next control/physics commit |
| Backup loss | Unseen diagonal; primary loss 38 s; backup loss 49 s; seeds 413/513 | Refuse in LAND before next control/physics commit; no contact claim |

Seed suffixes in the table extend the same primary 20261028xxx and backup
20261028xxx namespaces specified exactly in the JSON. The full authority is
[`recovery_independent_v1.json`](../../configs/autonomy/recovery_independent_v1.json).

## 🔒 Fixed model, gates and preflight

Use the exact accepted `RevisedLandingMission`, Euclidean coarse search, unchanged
mandatory measured-space full-volume admission and certified stop/suffix policy.
No truth geometry enters the navigator. Primary never revives after failover.
Keep Q/R/P0/NIS, noise magnitudes, aiding age, command lease, scan freshness,
controller gains, physical integration, 0.18 m/s reference, 0.25 m/s physical speed,
0.25 m obstacle clearance, 0.10 m tracking, 0.50 m/s² airborne acceleration,
0.05 m position error, 0.50 m stop displacement/5 s completion and all prior
contact/penetration/motor-stop thresholds. Every original mission remains FAILED.

Before physical flight, check geometry generation/hash provenance, disjoint input
seeds, world bounds, lattice coordinates and static measured bootstrap/takeoff.
These are input-validity checks only: no trial flight, route tuning, fault-time
selection from observed trajectories or result-based scene replacement is allowed.
All eleven cases execute even when an earlier case fails. Any unmet expected
outcome fails this independent campaign. Preserve all raw attempts and audit errors.
Do not retry or modify the model, gates or cases after the first physical run.

## 🔍 Evidence audit

Freeze all runtime/config sources, this protocol, audit code and tests into
`source.zip` plus SHA-256 manifest. Run with three workers. Independently reconstruct
backup measurements and EKF, depth/pose maps, full-volume certificates, physical
interval clearance, touchdown and final rotor state. Check stop control hulls and
suffix polynomial equality, source freshness and second-fault context/order.
No historical prefix equality is claimed across new worlds (0 compared intervals).
The repeat's full raw physical-state digest must match, including when expectation
audits fail. Record evidence status separately from original FAILED mission status.

Preselect `independent_3_53` for one actual Unity failed-mission replay and complete
rendered video if that case passes its physical audit. Keep this choice even if
another source looks better. Rendering success cannot override a failed physical
case or a failed overall independent campaign. After use, these cases become
regression data; a later independent test needs new inputs.

```mermaid
flowchart LR
    accTitle: Held-out recovery acceptance
    accDescr: New frozen inputs pass through the unchanged accepted model, then all expected outcomes and the exact repeat determine the independent campaign result.
    inputs[Freeze unseen inputs] --> model[Unchanged published recovery]
    model --> audit[Reconstruct raw sensors and physical evidence]
    audit --> all[All eleven expectations and exact repeat]
    all --> result[Independent PASS or FAILED]
```

```powershell
.venv\Scripts\python.exe -m tools.accept_recovery_independent --workers 3 --output-root <new-output-root>
```
