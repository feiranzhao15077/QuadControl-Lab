# Phase 1 viewer protocol

_Implementation of approved autonomy-phase1-viewer-v1; numeric acceptance values are in configs/autonomy/phase1_viewer.json._

---

The numerical chain remains Python controller -> mixer -> actuator -> motor ->
forces/torques -> RK4. Unity contains no Rigidbody, force application or independent
aircraft motion integrator. Assigning a received committed pose to a display Transform
is the only aircraft display update. Camera smoothing never changes that pose.

SimulationScheduler.iter_steps yields the original post-commit StepOutcome without
changing sensor/control/plant-input/RK4 ordering. run collects the same iterator.
SimulationRunner has an optional on_commit callback. Neither layer reads a wall clock.
Pacing, sockets, pause and UI requests are owned by visualization outside numerical work.

Each run has a fresh run_id. `state_index = completed_step_index + 1` and
`sim_time_s = state_index * dt_physics_s` for post-step samples. Do not label x_(k+1)
with the pre-step timestamp. Replay CSV uses state_time_s. Paired JSON uses timestamp.

Transport is TCP on 127.0.0.1:5057. A packet has a four-byte unsigned network-order
payload length followed by UTF-8 JSON, maximum 65536 bytes. Default display selection
is 50 Hz; selection preserves original sample values and is not interpolation.
There is one latest-state slot, four simultaneous clients maximum, and bounded
command/reply queues. Socket I/O is confined to workers and cannot back-pressure plant
state advancement. Skipped display samples are visible as sequence/index gaps.

| Message field | Meaning |
| --- | --- |
| schema | quadcontrol.viewer.v1 |
| run_id, sequence | New run identity and monotonically increasing display sequence |
| state_index, sim_time_s | Committed state identity, unaffected by heartbeat |
| position_enu_m, velocity_enu_mps | Native world coordinates, SI units |
| attitude_wxyz | Body FLU -> World ENU quaternion, truth display pose |
| angular_velocity_flu_radps | Native body angular velocity, rad/s |
| position_valid, velocity_valid | False means empty arrays, never fabricated zero estimates |
| observation_source | Source consumed by the experiment's controller |
| attitude_source | PLANT_TRUTH for this viewer, including the estimated-controller paired replay |
| source_sha256 | Replay input SHA-256; live mode uses the combined configuration hash |
| playback_state | RUNNING, PAUSED or COMPLETED |

Full source and environment provenance is stored in each independent run manifest,
not inferred from source_sha256 alone. Uncommitted source content is preserved in
source.zip, with per-file hashes, baseline commit and dirty status. These are development
artifacts, not clean-tree formal paired experiments.

Commands carry schema, kind=command, run_id, request_id and action. Supported actions
are play, pause and reset. Replies include acceptance/rejection, request_id and the
committed boundary index/time. Old run requests are rejected, duplicate requests do not
execute twice, and a reset aborts the old run and starts a new paused run. Existing
source/controller/actuator/clock state is reconstructed; no in-flight state is repaired.

Pause holds at a committed boundary. A paused run emits heartbeats with unchanged
simulation time/index. Host time is only transport/presentation time. Viewer loss
does not affect a benchmark run, which can proceed headless. User-requested pause/reset
is different from network disconnection and is recorded in events.jsonl.

Unity holds the last valid pose after 200 ms without a new state message and marks it
STALE. At 1 s or socket close it marks DISCONNECTED. It never extrapolates. Invalid
quaternions, incompatible schemas, decreasing indices/times, duplicate sequences and
retired run IDs are rejected. Missing paired position is displayed as NOT RECORDED;
the model uses an explicitly labelled orientation-display anchor and draws no path.

Coordinate mapping is p_Unity=(E,U,N), C=[[1,0,0],[0,0,1],[0,1,0]]. The viewer root's
mesh nose is +X, up +Y, left +Z. R_Unity=C R_wb C^-1. For Python wxyz, Unity xyzw is
(-qx,-qz,-qy,qw). Euler angles are derived only for native-frame instrument text.

Gates: same-sample position <=1e-4 m; attitude angle <=1e-3 rad; simulation time
<=1e-6 s; bit-identical fixed-step states and control outputs with telemetry enabled;
strict absence/source preservation. Unit attitude, +/-90 degree axis rotations,
combined rotations and q/-q equivalence are covered. Unity import, rendering and
play mode are separate required gates. Static C# compilation alone cannot pass them.
