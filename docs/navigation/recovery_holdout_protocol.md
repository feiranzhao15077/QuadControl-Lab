# Independent forest emergency-landing protocol

## 🎯 Frozen scope

On 2026-10-27, freeze three new 17-tree/68-solid forests, three start/goal
orientations and six scene/time/noise combinations before the first physical run.
The first combination has one exact repeat. The complete geometry, PCG64 recipe,
seeds, fault times and inherited gates are in
[`recovery_holdout_v1.json`](../../configs/autonomy/recovery_holdout_v1.json).
These cases were not used to develop the existing recovery controller. This is
finite held-out scenario validation, not a statistical reliability estimate or G7.

| Scene | Start → goal XY (m) | Primary loss (s) | Noise seeds (primary / backup) |
| --- | --- | --- | --- |
| West to east | (-5, -1) → (5, -1) | 40 / 57 | 20261027100–101 / 20261027200–201 |
| South to north | (1, -5) → (1, 5) | 40 / 57 | 20261027102–103 / 20261027202–203 |
| Diagonal | (5, 1.1) → (-5, -0.7) | 40 / 57 | 20261027104–105 / 20261027204–205 |

Scene construction deliberately reserves an open route strip: trunk centers are
2.15–4.7 m to either side, with irregular longitudinal spacing and canopy sizes.
This first holdout tests usable descent corridors. It does not test tight passages,
blocked landings, unknown terrain, moving obstacles or realistic depth errors.
The generator's strip and geometry are never passed to the navigator as a path or
free-space certificate; only simulated depth packets supply that evidence.

## 🔒 Unchanged implementation and gates

Reuse `RecoveryLandingMission` without modifying its controller, estimator, stop,
scan, landing or physical integration logic. Only new geometry/start/goal, noise
realization and primary transport start time change. Primary dropout lasts 10 s;
the invalid primary is never revived. Keep backup position healthy throughout.
Both position sources remain simulations sharing one noisy IMU and ideal heading.

Keep the prior 24-view, 1.25 s fresh post-settling scan, 12 s scan deadline,
150 ms aiding age, Q/R/P0/NIS, 0.18 m/s reference, 0.25 m/s physical speed,
0.25 m obstacle clearance, 0.10 m tracking, 0.50 m/s² airborne acceleration,
0.05 m estimate error, 0.50 m stop displacement and 5 s stop dwell deadline.
Require full observed swept-volume descent admission, ≥2 physically contacting
pads, ≤0.01 m penetration, ≤0.15 m/s impact, final speed ≤0.05 m/s and
rotors <1 rad/s. The known flat support plane remains the declared contact
exception. Every original mission stays FAILED even after successful safety landing.

PX4 documents position-loss responses that depend on the remaining navigation
capability.[^px4] Here descent requires the explicit backup and a certified volume;
this experiment does not implement PX4's controller or its complete fallback tree.

```mermaid
flowchart LR
    accTitle: Frozen independent landing verification
    accDescr: Seven frozen cases run through the existing plant, then independent raw sensor and physical checks determine evidence status while mission status remains failed.
    A[Freeze new scenes and faults] --> B[Existing recovery and Python plant]
    B --> C[Replay backup measurements and map certificates]
    C --> D[Audit physical contact clearance and motor stop]
    D --> E[Evidence PASS or FAIL; mission FAILED]
```

## 🧪 Execution and independent audit

Run five targeted scene/contract tests plus existing related recovery/navigation
tests. Freeze all source/configs, audit code and this protocol into `source.zip`
and SHA-256 manifest before any physical run. Execute seven tasks with at most
three worker processes. Retain every raw trial and failure. No result-dependent
scene filtering, retries, numerical changes or threshold relaxation are allowed.

Audit exact frozen protocol/world/start provenance; independently reconstruct
backup Gaussian noise and EKF output, depth maps and admission certificates;
check all 1 ms physical intervals and final ground/motor state. Confirm one
failover within 0.16 s of the frozen loss and that navigation began before it.
Recompute maximum position error from recorded audit-only truth. Compare repeat
full physical-state SHA-256. Old 60 s prefix equality is inapplicable to new worlds
and is reported as untested (0 intervals), rather than fabricated.

Preselect `holdout_2_57` for actual Unity failed-mission replay and complete video.
If it fails the physical evidence audit, report that failure without substituting
a successful case. One new-scene replay checks rendering integration; Python
artifacts cover all seven cases.

```powershell
.venv\Scripts\python.exe -m tools.accept_recovery_holdout --workers 3 --output-root C:\Users\15077\.codex\artifacts\quadcontrol-recovery-holdout
```

[^px4]: PX4, [Safety (Failsafe) Configuration](https://docs.px4.io/main/en/config/safety), consulted 2026-10-27.
