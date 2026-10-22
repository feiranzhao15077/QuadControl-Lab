# Phase 2 truth navigation delivery

G2 passed on 2026-10-19. This increment provides ideal truth-feedback navigation
using the existing formal Python plant. Estimated navigation and obstacle avoidance
are not implemented by this increment. Historical scientific results and
MinimalAttitudeEstimator are unchanged.

The new `navigation` package assembles the existing position controller, inner
pipeline, allocator, rotor model, force mapping, rigid-body dynamics and RK4 under
SimulationClock. Rates are 1 kHz physics, 100 Hz inner control and 20 Hz outer
control. Position references include analytic velocity and acceleration feedforward.
Unity receives committed states and does not integrate flight motion.

Ground contact uses four compliant landing pads. Their forces and moments enter
the existing environment channel at RK stages. Shutdown follows sustained contact
and low speed; subsequent rotor decay and contact settling are integrated normally.
There is no position/velocity clipping or touchdown state replacement. An allocation
failure terminates the new experiment and records its reason, requested wrench and
raw allocation, rather than supplying a fabricated command. The frozen V1 actuator
policy is not modified.

The thresholds and assumptions were frozen in phase2_truth_navigation.json before
the first navigation experiment. Contact/repeat diagnostics have their own frozen
phase2_contact_validation.json protocol. Exact files, hashes and uncommitted source
snapshots are retained in each run manifest/source.zip.

| Scenario | Tracking RMS (m) | Maximum tracking error (m) | Arrival hold maximum error (m) | Result |
| --- | ---: | ---: | ---: | --- |
| Offset hover | 0.050707 | 0.150000 | 0.000090 | PASS |
| Vertical takeoff / landing | 0.008050 | 0.027396 | 0.000181 | PASS |
| Diagonal waypoint | 0.013989 | 0.024004 | 0.008492 | PASS |
| Takeoff / three horizontal legs / landing | 0.015298 | 0.028932 | 0.009685 | PASS |

Across these four cases, maximum speed was 0.259872 m/s, maximum airborne
acceleration 0.487943 m/s², and maximum tilt 0.349481°. Both landing cases stopped
the motors after contact and completed settled landing. Maximum landing contact
speed was 0.060932 m/s and maximum pad penetration was 0.00196133 m. No allocation
failure or command saturation occurred. The frozen limits remain unchanged.

A separate unpowered 0.40 m contact-drop diagnostic compared 1 ms and 0.5 ms RK4
steps. Maximum matched position difference was 0.000143887 m, penetration difference
0.000143640 m and final position difference 6.94e-17 m, all below their frozen
diagnostic thresholds. Its peak penetration was about 0.01265 m: this stress drop is
a numerical diagnostic outside the controlled-landing profile, not an accepted
landing task. Controlled landings above stayed below the 0.01 m landing limit.

Two independent 2000-step repeats had identical state bytes. Trace checks verified
200 inner and 40 outer calls, with explicit benchmark provenance and current
observation timestamps. A further 2000-step run after the display-metadata extension
matched the earlier state hash exactly and supplied complete scenario/mission/reference
metadata to its observer. Six signed-axis reference checks, contact-force invariants,
display contracts, TCP controls and an injected allocation-failure test passed
(16 targeted tests). The TCP test's receive loop was corrected to honor its existing
four-second deadline instead of failing on a shorter individual socket timeout.
No full-project suite or frozen scientific experiment was rerun.

Actual Unity 6000.3.15f1 Play Mode imported the final viewer UI and displayed the
navigation recording. The probe checked 501 original offline Transform fixtures
and 779 navigation replay observations against the source CSV. Maximum display
position, attitude and time errors were 3.65115e-6 m, 1.63480e-8 rad and 3.55271e-15 s.
Play/pause/reset, cleared trails, stale pose hold and disconnect behavior passed.
The navigation screenshot was inspected and shows actual plant trajectory, task
phase and reference coordinates. This is recorded-state visualization, not a claim
of an interactive live navigation command service.

Evidence locations under `E:\deepseekworks\QuadControl-Lab-v2-autonomy`:

- `results/autonomy/phase2_acceptance.json`: consolidated G2 report.
- `results/autonomy/phase2/suite-9c8a6f87e26140abae02b7564de4afae.json`: all four cases.
- `results/autonomy/phase2/validation-1436cb580a6d49729875bc2028ba353e/manifest.json`: repeat and contact diagnostics.
- `results/autonomy/unity-acceptance-247da456e87249d9a22db809814845a4`: Unity verdict, comparison, state observations, logs and PNGs.
- `results/autonomy/unity-acceptance-ca28e98d7f764ef0aa312a791a1e91aa`: retained failed launch with missing license access.

Run from PowerShell at the independent worktree:

```powershell
.\.venv\Scripts\python.exe -m navigation --scenario hover_offset
.\.venv\Scripts\python.exe -m navigation --suite
```

Each invocation creates new identities and preserves previous artifacts. The suite
runs the four frozen cases. For the already completed multi-waypoint recording:

```powershell
.\tools\run_viewer.ps1 -Source 'E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase2\truth-nav-e5abade491cd4985bc0436bcf0898c19\trajectory.csv'
```

Open `E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer` in
Unity 6000.3.15f1, open Assets/Scenes/Viewer.unity and enter Play Mode. Select
Connect Python on port 5057, then Play. The source starts paused. The navigation
recording covers the complete 88.4 s takeoff, waypoint and landing run.
The Recorded replay button selects the bundled historical attitude experiment.

To reproduce numerical diagnostics or the automated Unity navigation acceptance:

```powershell
.\.venv\Scripts\python.exe -m tools.accept_navigation
.\.venv\Scripts\python.exe -m tools.accept_viewer --source 'E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\phase2\truth-nav-e5abade491cd4985bc0436bcf0898c19\trajectory.csv'
```

This machine has both a regular Unity Hub installation and a Microsoft Store Hub.
The failed launch auto-started the regular Hub without the required entitlement.
Restoring the signed-in Store Hub restored Editor license access. For this environment,
start the Store Hub owning the active license before launching the Editor. No credentials
are copied and no licensing errors are bypassed.

The cases use low-speed, noise-free, disturbance-free truth observations in a small
open space, with simulation-assumption motor/contact parameters. Arbitrary interactive
goals, estimated state feedback, obstacle sensing/planning and full mission fault
responses remain later work. G2 is development evidence for these cases, not a
general stability or real-flight safety claim. No commit or push was made.
