# Phase 1 delivery and current validation

_Phase 1 / G1 passed actual Unity Editor Play Mode acceptance on 2026-10-19._

---

Open PowerShell at `E:\deepseekworks\QuadControl-Lab-v2-autonomy`.
The independent environment is already installed in .venv. To recreate it later:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-autonomy.lock.txt
```

For read-only replay over TCP:

```powershell
.\tools\run_viewer.ps1
```

For real fixed-step Python plant telemetry:

```powershell
.\tools\run_viewer.ps1 -Live
```

Both start paused. After the Unity viewer connects on port 5057, press Play. To
start headless automatically, add -Autoplay. -Live -AttitudeStep enables the historical
fixed +10 degree roll reference; this is not a navigation task and has no ground model.
Ctrl+C stops the service and saves the run status. Runs are written under
`E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\viewer` with unique IDs.

For a bounded one-second headless smoke run (no Unity client required):

```powershell
.\tools\run_viewer.ps1 -Live -Autoplay -Once -Duration 1
```

An offline display asset is included at
`E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer\Assets\Resources\Viewer\DefaultReplay.bytes`.
It contains 501 selected original states from the historical attitude-step baseline CSV.
The source SHA-256 is 0aeb346f4c7b0276e68e57d2c5b716a782752fdd088e62bbd89ade27b7f64750.
No source artifact was modified. To export another file, use a new destination:

```powershell
.\.venv\Scripts\python.exe -m visualization export <source.csv-or-json> <new-output.bytes>
```

Existing destinations are refused. To use another offline asset, select the generated
TextAsset as the new default in a reviewed change; TCP replay accepts --source directly.
Formal paired JSON displays attitude_truth and explicitly reports missing position.

To initialize the scene:

```powershell
.\tools\initialize_viewer.ps1
```

Then open `E:\deepseekworks\QuadControl-Lab-v2-autonomy\unity\QuadControlViewer` with
Unity 6000.3.15f1, open Assets/Scenes/Viewer.unity and enter Play Mode. The bootstrap
creates the display model, grid, camera, trajectory and UI Toolkit panel. Use
Recorded replay or Connect live, followed by Play/Pause/Reset run. No flight controller
runs inside Unity. Unity has successfully imported the project, generated its .meta
files, compiled the scripts and rendered the scene. The sidebar scrolls in shorter
windows rather than shrinking control rows into one another.

To repeat the bounded real Editor / Python integration acceptance:

```powershell
.\.venv\Scripts\python.exe -m tools.accept_viewer
```

This creates a fresh `results/autonomy/unity-acceptance-<UUID>` folder, starts the
real fixed-attitude Python plant paused, and launches an owned Editor process in
Play Mode. An Editor-only probe submits the actual UI Toolkit buttons and observes
the actual aircraft Transform. A separate loopback relay withholds telemetry and
then disconnects to verify stale/disconnected behavior. It does not modify the
production numerical model or add flight physics in Unity. The Editor and Python
workers created by the acceptance are closed afterward.

The original Unity project, its assets and its automatic-push Git hook are not touched.
The new viewer is inside the independent Python worktree and has no nested repository.

Validation completed so far:

The two targeted pytest batches passed 29 and 17 tests respectively (46 total).
The bounded live CLI smoke run completed with 1000 physics samples. No full-project
test suite or frozen scientific experiment was rerun.

- Python protocol/source adapters and the existing scheduling/plant tests passed.
- TCP command integration covers stale run rejection, pause timestamps, reset identities
  and durable interrupted/reset-aborted records.
- The 1000 post-step states and 100 control outputs captured before scheduler changes
  match the modified default runner bit for bit; streaming states match too.
- All viewer C# scripts compile against the installed Unity 6000.3.15f1 assemblies.
- A pure managed C# contract check processes 501 actual replay samples and six signed
  axis rotations, including float conversion, retired runs and absent-position rejection.
  Maximum orientation-basis error was 1.2322992731110872e-8.
- Ruff and mypy passed for the new Python modules at the recorded check point.

Initial licensing history: the Editor was tried with batch/no-graphics, batch/graphics and normal UI startup.
Both headless and UI attempts reported unavailable access token / Editor entitlement
and "No valid Unity Editor license found". Batch exited 198. The normal attempt
also reported missing com.unity.editor.ui. This records what the current launch can
access; it does not establish why the user's previous launches worked.

Historical evidence logs are in `E:\deepseekworks\QuadControl-Lab-v2-autonomy\.local`:
unity-create.log, unity-create-retry.log, unity-editor-normal.log,
prestream-reference.npz and numerical-equivalence.json. The bundled C# checker is
`E:\deepseekworks\QuadControl-Lab-v2-autonomy\tools\check_viewer.ps1`.

Licensing recovered after Hub was started. The initializer completed with exit code
0 and `QUADCONTROL_VIEWER_SCENE_READY`. The final runtime evidence is:

`E:\deepseekworks\QuadControl-Lab-v2-autonomy\results\autonomy\unity-acceptance-e08a2b0d77314b1b8f9ce90bb19d9444`

| Check | Result |
| --- | --- |
| Editor version / runtime exceptions | 6000.3.15f1 / none in the final run |
| UXML, theme, world and control row layout | Imported and rendered; screenshot inspected |
| Actual Unity Transform / native full-pose replay | 501 records checked |
| Actual Unity Transform / durable Python live samples | 28 displayed samples matched |
| Maximum position / attitude / time error | 3.651147928649449e-6 m / 1.6347972828436868e-8 rad / 2.220446049250313e-16 s |
| Frozen G1 limits | 1e-4 m / 1e-3 rad / 1e-6 s; all passed |
| Offline and live Play / Pause / Reset | Passed; paused time held and reset replaced the run identity |
| Stale and disconnected telemetry | Explicit labels; actual aircraft pose held, without extrapolation |
| Python numerical equivalence | Prior bit-identical 1000-step / 100-control check retained |

`unity-verdict.json` records runtime checks, `comparison.json` records errors,
`unity-samples.jsonl` records source packets and actual Unity poses, and `editor.log`
records import/play/shutdown. `runs/` retains each Python source snapshot, manifest,
sample CSV and command events. Four PNGs show initial/offline replay/live/disconnected
states. The live scenario intentionally stopped via reset and operator interruption;
those manifests retain `RESET_ABORTED` / `INTERRUPTED`, rather than claiming a completed
flight task. No navigation, estimation or obstacle-avoidance result is asserted.

The two earlier runtime evidence folders are preserved:
`unity-acceptance-9c8cf1f8e9094070bd492658d37c7f94` and
`unity-acceptance-4e6d4240f0b2447781aea4aec9762a2a`.
Both exercised the controls successfully but failed the strict runtime-error gate
because the probe entered Play before Unity had created its default Search index.
The first also revealed the compressed control-row layout. The probe now waits for
startup callbacks before entering Play. This ordering follows the observed error
and Unity's [SearchDatabase initialization source](https://github.com/Unity-Technologies/UnityCsReference/blob/master/Modules/QuickSearch/Editor/Indexing/SearchDatabase.cs),
which defers first-use index creation when Play is pending. No errors are suppressed.

G1 is passed. Subsequent navigation work froze its scenarios and thresholds before
experiments; its independent results are recorded in phase2_delivery.md.
