# Phase 6 complete mission and failure handling

Development gate status: **G6 PASS under v2**. Both feedback arms completed the
full physical mission. Six fault types across twelve injected trials and actual
Unity rendering through landing/completion passed. The initial v1 gate failed its
no-path branch and remains preserved.

## Runnable increment

```powershell
Set-Location E:\deepseekworks\QuadControl-Lab-v2-autonomy
.venv\Scripts\python.exe -m navigation.full_mission --scenario full_observed_detour
.venv\Scripts\python.exe -m navigation.full_mission --scenario full_observed_detour --estimated
.venv\Scripts\python.exe -m navigation.full_mission --scenario depth_stale --estimated
.venv\Scripts\python.exe -m tools.accept_mission
.venv\Scripts\python.exe -m tools.accept_viewer --source <absolute-trajectory.csv> --complete-mission
```

The physical runner remains the existing plant/controller/allocator/rotor/ground/RK4
composition. `navigation/mission.py` owns mission states and references, with no
plant or complete obstacle-map handle. `navigation/full_mission.py` owns sensor and
audit composition; `tools/audit_mission.py` independently reconstructs accepted
measurements and checks physical responses. Existing Phase 5 interfaces retain
their original behavior.

```mermaid
stateDiagram-v2
    accTitle: Full autonomous simulation mission
    accDescr: Start grounded, certify takeoff, observe and replan between stopped segments, certify landing, then complete after contact and motor stop. Faults stop inside previously certified space or terminate the experiment.
    [*] --> READY
    READY --> TAKEOFF: Measured vertical capsule certified
    TAKEOFF --> HOVER: Cruise reference reached
    HOVER --> REPLAN: Dwell and accepted state settled
    REPLAN --> NAVIGATE: Short observed segment certified
    NAVIGATE --> HOVER: Segment ends at rest
    HOVER --> LAND: Goal dwell and landing capsule certified
    LAND --> COMPLETED: Contact dwell and motor decay
    NAVIGATE --> HOVER: Fault / certified stop
    REPLAN --> HOVER: Fault / certified hold
    HOVER --> FAILED: Fault response verified
    READY --> FAILED: Uncertified launch or invalid input
    TAKEOFF --> FAILED: Invalid input / terminate
    NAVIGATE --> FAILED: Invalid localization or persistent saturation
    LAND --> FAILED: Invalid input / terminate
```

## Evidence and boundaries

Thresholds, maps, fault injections and response policies are frozen in
`configs/autonomy/phase6_mission.json`; see `phase6_protocol.md`. Nominal tracking,
clearance, estimator and actuator limits are inherited without relaxation.

Ground operations use an explicitly identified **ideal support-plane-filtered
volume-depth sensor**, with known horizontal ground. This differs from raw Phase 5
depth. Every obstacle remains measured, including floor-touching boxes. Complete
vertical swept capsules require observation-only certificates before arming or
descending. Floor geometry is a declared contact exception. Cruise planning
remains on a fixed altitude in a static world.

Depth and command-session failures can use a continuous p/v/a-preserving reference
stop only if its complete Bezier hull lies in the previous certificate. A separate
physical audit checks ≤0.50 m displacement and ≤5 s stop completion. Invalid
localization and persistent saturation terminate the numerical experiment before
another control/plant commit; they establish no physical emergency-flight ability.
The command-disconnect test models a mission command lease, independently of the
viewer connection. All fault tasks retain FAILED status.

First physical development run, retained separately:
`results/autonomy/phase6/probe-4a32420ba6ab455e979a37ca4592d146/`.
The source archive predates nonnumerical acceptance-tool changes and final
heartbeat/final-rotor audit additions. It is development evidence, not the final
source-frozen gate. No previous-stage result is overwritten.

Independent Phase 7 scenarios, noisy/delayed sensors, dynamic obstacles, real
segmentation, real-time execution, standalone deployment and physical flight are
not established by this development increment. No automatic commit or push.

## Final development evidence

| Feedback | Duration (s) | Max tracking (m) | Max speed (m/s) | Touchdown speed (m/s) | Final rotor (rad/s) |
| --- | --- | --- | --- | --- | --- |
| IDEAL_BENCHMARK | 209.411 | 0.036409 | 0.170204 | 0.019064 | 0.602929 |
| ESTIMATED | 209.481 | 0.036408 | 0.170204 | 0.019064 | 0.016631 |

All 890,540 committed intervals passed continuous collision audit. Minimum surface-clearance lower bound: 1.349999 m (support-plane contact is separate). Maximum fault-stop displacement: 0.155494 m; latest stop-dwell completion: 2.358 s after detection. Limits remain 0.50 m and 5 s.

| Fault | Trials | Verified response |
| --- | --- | --- |
| Stale depth | Truth + estimated | Certified stop and hover, FAILED |
| Mission heartbeat dropout | Truth + estimated | Certified stop and hover, FAILED |
| Zero-budget planning timeout | Truth + estimated | Certified hover, FAILED |
| Sealed-room no path | Truth + estimated, new v2 runs | Three failed scans, certified hover, FAILED |
| Actual controller saturation from reference stress input | Truth + estimated | 0.20 s persistent flags; terminate before next commit, FAILED |
| Stale localization | Estimated + identical repeat | Consumer rejection before next commit, FAILED |

Both original 2 s numerical hashes are unchanged. The localization-failure repeat
has a bit-identical physical prefix. Every accepted estimated-control observation
retains ESTIMATED provenance; no truth fallback or vehicle-state replacement.

Actual Unity 6000.3.15f1 Editor Play Mode passed 501 historical fixtures and 6,412
navigation/world frames, including READY, TAKEOFF, HOVER, NAVIGATE, LAND and
COMPLETED. REPLAN is a synchronous transition audited in events, and need not
occupy a 50 Hz render frame. Maximum rendering position error: 3.6512e-6 m.
Play/pause, reset, stale and disconnect holds passed. The inspected screenshot
shows COMPLETED at t=209.481 s, position (3,0,0.118) m and zero displayed speed.

Focused validation: **22 tests passed**; new-module/tool Ruff checks passed;
managed C# checks passed (501 records / 6 axis cases); actual Unity runtime passed.
Frozen historical research experiments were not rerun.

Artifacts:

- Consolidated report: `results/autonomy/phase6_acceptance.json`.
- Final v2 suite: `results/autonomy/phase6/acceptance-624b662c514245dbb24da6925f07d238/manifest.json`.
- Failed v1 suite: `results/autonomy/phase6/acceptance-9e1dbcd0557e432f8459e581b9eb1b09/manifest.json`.
- Unity: `results/autonomy/unity-acceptance-1137a4dc7e2e44b78a42da40f1636e8c/`.
- Source, tests and validation: `results/autonomy/phase6/delivery-2fa34c73521343c3b4fbdd027bdacc67/`.

## Preserved v1 failure and v2 fixture correction

V1's tight sealed room could not certify the complete vertical capsule using its
finite angular bins. Both cases were safely rejected at t=1 s, before arming;
the intended cruise no-path branch was not exercised, so v1 correctly stayed FAILED.
V2 changes only that fixture: inner walls at +/-3 m, exterior goal (5,0,2.5) m.
A dedicated sensor-only test proves takeoff admission and NO_PATH in the cruise
observed map before the physical reruns. No gains, sensing resolution, clearance,
planning deadline, stop limit or expected failure response was relaxed.

Twelve unchanged trial recordings and two regressions were reused only after
checking identical numerical source and every consumed case input. Original v1
execution identities and archives remain attached; each reused result has an
explicit equality record. Both v2 no-path cases ran in fresh child processes.
The Unity recording is an unchanged complete estimated-feedback case, bound by its
actual CSV SHA. See phase6_protocol.md for the exact excluded, nonconsumed keys.

Next: Phase 7 independent acceptance, 20 independent reachable tasks in each
truth/estimated x known/observed-map group. These development cases do not replace
those independent tasks. Ground operation still assumes ideal support-plane
segmentation and known flat ground; only one injected fault is tested at a time.
