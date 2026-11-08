# QuadControl autonomy development

_Approved route, 2026-10-19. Development starts from 123ab8a; this document does not promote the historical attitude experiments into navigation evidence._

---

Python owns rigid-body state, actuator state, fixed-step integration and simulation time.
Unity displays committed states and submits acknowledged UI requests. The existing
MinimalAttitudeEstimator and frozen Phase 3.7 results remain unchanged.

Current development connects the running guarded L2 forest mission to Unity,
followed by measured simulation-performance work and interactive task admission.
See the [current direction](development_direction.md) and
[live mission operation](live_mission_viewer_delivery.md). The phase table below
retains the historical gate structure and its individual evidence limits.

The independent worktree is `E:\deepseekworks\QuadControl-Lab-v2-autonomy`, on
`feat/autonomy-unity-viewer`. Commit/push follows explicit session authorization. The original
source checkout and `E:\鏃犱汉鏈簎nity` are not development targets.

| Phase | Dependency | Runnable increment | Current status |
| --- | --- | --- | --- |
| 0 | Approved route | Source/environment audit and explicit contracts | Recorded in phase0_audit.md |
| 1 | 0 | Artifact replay, loopback service, Unity viewer, numerical equivalence | G1 passed: actual Editor Play Mode, rendering, live controls and pose comparison |
| 2 | 1 | Formal-plant truth-navigation hover, ground contact, takeoff/landing and references | G2 passed: four frozen scenarios, deterministic repeat, contact convergence and Unity replay |
| 3 | 2 | Dynamically suitable attitude/navigation estimation from simulated measurements | G3 passed: four estimated-feedback scenarios, five fault rejections and Unity replay |
| 4 | 2 | Authoritative world, inflated map, feasible static-obstacle trajectories | G4 passed under low-speed v3: six obstacle missions, two braking diagnostics, five preflight rejections and Unity geometry replay |
| 5 | 4; estimated arm also needs 3 | Finite-FOV sensing, observed map and local replanning | G5 passed under v3 ideal volume-depth/fixed-plane scope: four observed-map flights, both-arm rejection audits, visibility invariance and Unity dynamic replay |
| 6 | 2-5 | Mission states and fault responses validated end to end | G6 passed under v2: full both-arm ground missions, six fault types, independent response audits and Unity completion replay |
| 7 | All relevant gates | Frozen independent acceptance scenarios, all successes/failures retained | G7 V2 passed: 80/80 new independent tasks, 4/4 extra deterministic repeats and two complete Unity replays. V1 interrupted record (58/72 passed, 14 failed) retained; see phase7_v2_delivery.md |
| Noise robustness | Ideal G7 and noise development | Bounded-pose certification and smooth takeoff startup | Fixed nine-attempt startup v2 regression passed: six complete primary flights, two unchanged expected rejections, one identical repeat; 91 tests and complete Unity replay passed. See takeoff_startup_delivery.md. Prior failed campaigns retained. |
| Estimator covariance | Frozen noise and startup v2 | Declared Q/R/P0 matching | Characterization complete: 100 tests, 8,192 paired ensemble records, 12 audited tasks (2 complete, 10 failed). Original gates and all failures retained; see covariance_matching_delivery.md. |

```mermaid
flowchart LR
    accTitle: QuadControl Development Gate Dependencies
    accDescr: Visualization precedes control integration. Truth navigation supports planning development, while full estimated navigation additionally requires the estimator gate.
    phase_zero["0 Audit"] --> phase_one["1 Viewer"]
    phase_one --> phase_two["2 Truth navigation"]
    phase_two --> phase_three["3 Navigation estimation"]
    phase_two --> phase_four["4 Known-map planning"]
    phase_four --> phase_five["5 Observed-map planning"]
    phase_three -->|"estimated arm"| phase_five
    phase_five --> phase_six["6 Mission and failures"]
    phase_six --> phase_seven["7 Independent acceptance"]
```

Phase 1 passed actual Unity 6000.3.15f1 Play Mode acceptance on 2026-10-19.
The viewer rendered offline and real Python telemetry, acknowledged play/pause/reset,
and held the last pose on stale or disconnected telemetry. All 501 bundled records
and 28 live displayed states were checked against their native coordinates; the
maximum position error was 3.6512e-6 m. Reproduction commands, screenshots and failed
attempts are recorded in phase1_delivery.md. This gate establishes visualization,
not autonomous navigation.

Phase 2 passed the frozen truth-navigation development gate on 2026-10-19.
The formal Python plant completed offset hover, vertical takeoff/landing, a diagonal
waypoint and a three-leg waypoint mission with landing. Navigation tracking remained
within the predeclared limits, and an actual Unity client displayed the recorded
plant states with task/reference provenance. See phase2_protocol.md and
phase2_delivery.md. Its feedback source is explicitly IDEAL_BENCHMARK.

Phase 3 passed the ideal aided-navigation development gate on 2026-10-19.
The separate navigation estimator consumes simulated IMU increments plus simulated
position/yaw fixes; every accepted controller observation is ESTIMATED. Four frozen
missions, five rejection cases, repeatability and the Phase 2 numerical regression
passed. Unity displays recorded physical states with estimated-feedback provenance.
The initial failed takeoff/landing runs are preserved. See phase3_protocol.md,
phase3_delivery.md and results/autonomy/phase3_acceptance.json. Known zero biases,
stationary initialization and ideal truth-derived aiding limit this result; obstacle
avoidance is the next development gate.

The following approved v0 operating envelope is retained for later phase protocols:
single vehicle; static obstacles; ideal simulated measurements; approximately
20 x 20 x 6 m world; routes up to 20 m; 1 ms physics; 100 Hz inner control; 20 Hz
outer control; maximum speed 0.5 m/s, acceleration 0.5 m/s^2, jerk 1 m/s^3,
and tilt 15 degrees. These are proposed experiment limits, not achieved results.

Before each new phase experiment, freeze its complete thresholds, scenario identities,
sources, seeds and failure policy in a new protocol. Preserve all failed runs. Do not
change thresholds retroactively. Separate truth navigation, external simulated
odometry and sensor-driven estimated navigation. No implicit truth fallback is allowed.

Later gates retain the approved target/hover/trajectory tolerances, minimum 0.25 m
surface clearance, verified braking reserve, explicit planning deadlines, and
20 independent reachable tasks per truth/estimated x known/unknown-map group.
They must not be claimed before their corresponding implementations and audits exist.

Phase 4 passed its lower-speed v3 known-map development gate on 2026-10-19. Both
feedback arms completed block detour with takeoff/landing, wide passage and 3D
overflight. All continuous numerical intervals and the actual Unity geometry replay
passed. Failed v1/v2 braking attempts remain preserved; no distance or deadline gate
was relaxed. Normal route reference speed is 0.15 m/s. See phase4_protocol.md,
phase4_delivery.md and results/autonomy/phase4_acceptance.json. Finite-FOV sensing
and observed-map replanning are the next gate.

Phase 5 passed its v3 observed-map development gate on 2026-10-19. The navigator
receives finite-FOV measurement packets and accepted localization, with no complete
geometry input. Both feedback arms complete a detour and an occluded pair using
certified short segments and updated observed maps. Independent voxel reconstruction,
occlusion counterfactuals and actual Unity dynamic-scene comparison passed. Earlier
logging/progress failures and the v2 visibility failure remain preserved. Scope is
ideal volume-depth sensing at fixed altitude with goal-hover completion, not full
unknown-map takeoff/landing or real localization. See phase5_protocol.md,
phase5_delivery.md and results/autonomy/phase5_acceptance.json. Phase 6 full mission
states and validated fault responses are next.

Phase 6 passed its v2 full-mission development gate on 2026-10-19. Both feedback
arms complete certified takeoff, observed-map detour, goal dwell, landing and
motor stop. Six fault types across twelve injected trials pass their declared
responses. Ground operation uses explicitly identified ideal support-plane-filtered
volume-depth with known flat ground. The failed v1 tight-room fixture is preserved;
v2 corrects only that fixture, reusing unchanged cases after source/input identity
checks. 22 focused tests and actual Unity playback through COMPLETED passed. See
phase6_protocol.md, phase6_delivery.md and results/autonomy/phase6_acceptance.json.
Phase 7 independent acceptance remains pending.

The agreed progressive forest scene track starts with Level 1: a 20 x 20 m plot,
seven irregular trees, shared solid trunk/canopy geometry and two clearings. Both
feedback arms completed the full observed-map crossing and landing on 2026-10-20.
27 focused tests, continuous audit of 418,892 intervals and actual Unity natural /
audit rendering passed. See forest_level1_protocol.md, forest_level1_delivery.md
and results/autonomy/forest_level1_acceptance.json. More difficult scene levels
and Phase 7 independent acceptance remain separate.

Level 2 mixed-density forest passed its v2 development gate on 2026-10-20. The
20 x 20 m scene has 17 irregularly clustered trees / 68 shared solids and a 10 m
crossing. Both feedback arms complete 15 certified local segments, a 12.535534 m
reference route and full landing. All 526,992 physical intervals pass continuous
audit; maximum tracking error is 0.051174 m and minimum obstacle clearance is
1.313684 m. The v1 southern detour was explicitly aborted after its best possible
total reference length exceeded 20 m; it remains preserved and is not an accepted
fault trial. V2 moves four peripheral trees and adds a conservative offline wide
bypass check, keeping all inherited flight/task limits. 31 focused tests and actual
Unity comparison of 8,073 forest frames passed. See forest_level2_protocol.md,
forest_level2_delivery.md and results/autonomy/forest_level2_acceptance.json.
Later scene levels, realistic sensor errors and independent Phase 7 remain separate work.

Level 3 turns-and-dead-ends passed its frozen development gate, delivered on
2026-10-21 (protocol frozen 2026-10-20). Six fresh flights cover slalom, dead-end
retreat/detour and sealed rejection across both feedback arms. Four reachable
missions finish landing; two sealed missions remain FAILED as expected after
hovering and termination, with zero cruise segments. All 1,286,906 physical
intervals pass; maximum tracking error is 0.050622407 m and minimum obstacle
clearance is 1.267234183 m. 37 focused tests and two actual Unity sessions
matching 9,477 forest frames pass. The sealed rejection occurs while hovering
and adds no braking-from-motion evidence. See forest_level3_protocol.md,
forest_level3_delivery.md and results/autonomy/forest_level3_acceptance.json.
Level 4 multipoint inspection/return landing is next. Realistic sensor errors
and the independent 80-task Phase 7 campaign remain pending.

Level 4 ordered hover patrol passed its frozen development gate on 2026-10-21.
Both fresh truth and estimated flights visit three inspection points, continuously
dwell for 3 s at each, return home, dwell and land with contact/motor-stop checks.
The map, certificates, time and path budget remain cumulative across goals.
45 focused tests and actual Unity patrol progress/geometry replay pass.
This validates hover inspection, without photographic or semantic recognition.
See forest_level4_protocol.md, forest_level4_delivery.md and
results/autonomy/forest_level4_acceptance.json. The agreed four forest levels are
complete. Ideal sensor assumptions persist; independent Phase 7's 80 tasks and
realistic sensor errors remain pending.


Post-failure certificate development is recorded in certificate_development.md. The V1 raw campaign remains unchanged; its RUNNING marker is stale after interruption. The V2 scan policy and certificate changes are development work, not a replacement independent acceptance result.

V2 certificate development completed 16/16 fresh full-flight regressions, covering all 14 original failures and two prior-pass controls. The minimum independently reconstructed obstacle clearance was 1.161099 m, maximum tracking error 0.050622 m, and 3,467,466 committed 1 ms intervals were verified. See certificate_development.md for the explicit new scan-head assumption and linked result artifacts; this is not independent G7 acceptance.

G7 V2 independent acceptance subsequently passed on 2026-10-21: all 80 new tasks
passed (20/20 in each known/observed-map and truth/estimated-feedback group), and
all four preselected additional repeats reproduced their physical-state digests
exactly. The numerical sources stayed frozen throughout the campaign. 57 focused
tests and two preselected actual Unity complete-mission replays/videos passed.
Earlier pending statements above describe the state at those historical deliveries.
See [the independent V2 delivery](phase7_v2_delivery.md) and
[its frozen protocol](phase7_v2_protocol.md) for metrics, source fingerprints and
all evidence paths. The V1 failures and 16-case development regression remain
separate records. This result covers the five declared static geometry families,
ideal aided localization/depth and the explicit rolling scan-head assumption;
realistic sensor errors, moving obstacles and hardware performance remain unvalidated.

The first white-sensor-noise development round completed on 2026-10-21; see
[the noise protocol](sensor_noise_protocol.md) and [delivery](sensor_noise_delivery.md).
All 12 declared attempts were retained: 5/10 primary tasks completed and 2/2
additional low-noise repeats were identical. Both zero-noise controls matched
their previous G7 V2 state digests exactly. Low noise completed both map modes;
medium noise completed the known-map task but failed observed-map startup
certification (minimum estimated origin spread 6.130 mm versus the existing
5 mm limit). Higher position-noise levels triggered estimator innovation
rejection. 54 focused tests, audits of 966,172 primary physical intervals and
one actual Unity complete-mission replay/video passed. The baseline metadata
lookup error and its separate reconciliation are retained in the report.
This is a two-map, two-seed development characterization with ideal heading/depth
and zero biases, not a new independent acceptance or a full GPS model.
Priority is now noise-aware startup certification and consistent measurement
noise configuration before dropout or wind experiments.

The subsequent pose-bounded bootstrap development round completed all nine
declared attempts on 2026-10-21. See [the protocol](bootstrap_noise_protocol.md)
and [actual delivery](bootstrap_noise_delivery.md). The original medium-noise
case now receives a measured-space takeoff certificate at 2.65 s, and all three
medium-noise seeds pass startup and reach mission-state completion. Overall
acceptance remains FAILED: two medium-noise flights exceed the unchanged
0.5 m/s^2 airborne-acceleration limit during near-ground takeoff (0.504267 and
0.502912 m/s^2). Of eight primary tasks, four pass all gates, two fail this gate,
and two retain their expected high-noise estimator rejection. The extra repeat
reproduces the original failed trace exactly. 75 focused tests and independent
reconstruction of 1,236,635 primary physical intervals passed. The actual Unity
diagnostic replay is linked with its source flight's FAILED gate status.
All previous records and limits remain unchanged. The next issue is thrust
establishment and compliant-contact release during takeoff; startup-space
certification and complete-flight acceptance are recorded separately.


The subsequent fixed 2 s certified thrust startup passed all nine declared development attempts on 2026-10-21, including both prior takeoff-acceleration failures. All original physical gates and failed campaigns remain unchanged. See [the startup protocol](takeoff_startup_protocol.md) and [delivery](takeoff_startup_delivery.md). This is existing-map development, not a new G7 or real-GPS claim.

The 2026-10-22 opt-in covariance-matching round is implemented and characterized. Matching corrected innovation scales without widening any gates. Characterization completion does not promote failed flights; see [protocol](covariance_matching_protocol.md) and [delivery](covariance_matching_delivery.md).

The subsequent explicit bounded position-rejection regression passed all twelve evidence audits:
seven complete flights and five precision refusals before any control/physics step.
All three medium-noise seeds completed; the repeat and two legacy controls retained
their required exact digests. 104 related tests passed. The original NIS measurement
threshold and physical gates remain unchanged; safe precision refusal is not a flight
pass. See [protocol](guarded_covariance_protocol.md) and
[delivery](guarded_covariance_delivery.md). High-noise and GPS-scale localization
remain unsuitable for the current near-obstacle precision budget.

On 2026-10-23 actual Unity Editor replay verification passed for the latest guarded
medium-noise obstacle-map flight and, separately, the existing ideal-sensor L1 forest
baseline. Both include complete mission videos and frame provenance. See
[Unity replay delivery](guarded_unity_delivery.md). The forest baseline does not
establish a combined guarded-noise forest flight result.

The subsequent L1 guarded-noise forest joint regression passed all four complete
flights (three fixed medium-noise seeds plus one exact repeat), all evidence audits
and 112 tests. Original seven-tree/28-solid geometry and all gates remained intact.
Minimum independently reconstructed surface clearance exceeded 1.411277 m. The
preselected new noisy forest source also passed actual Unity full-mission replay
with 6,206 matched states and a 724-frame video. See
[joint protocol](guarded_forest_protocol.md) and [delivery](guarded_forest_delivery.md).
This remains existing-map development with ideal heading/depth and known zero biases.

The L2 denser forest/noise joint development passed three fixed seeds plus an exact
repeat, 119 tests and all independent audits. The original 17-tree/68-solid
geometry and L2 navigation gates remained intact; each flight made 13 local plans.
Minimum surface clearance was 1.299759 m. Actual Unity complete replay matched
7,489 states, with a 870-frame video. See
[L2 protocol](guarded_forest_l2_protocol.md) and [delivery](guarded_forest_l2_delivery.md).
The same ideal heading/depth, known-zero-bias and scan-head assumptions apply.

The 2026-10-25 L2 speed ladder passed both .18 and .20 m/s tiers, four flights each,
with all original gates and exact repeats preserved. 124 tests and actual Unity
complete replay/video passed. Minimum surface clearance was 1.302736 m.
Only reference speed changed; old defaults remain .15 m/s. See
[speed protocol](guarded_forest_speed_protocol.md) and [delivery](guarded_forest_speed_delivery.md).

The 2026-10-25 position-transport characterization preserved original sample times
and noise draws: one 50ms loss burst completed for three seeds and an exact repeat.
20ms delayed fixes and a 200ms loss burst triggered the original estimator refusal;
these remain FAILED partial flights, not safe landings. 134 tests, independent
transport/estimator/physics audits and actual short-loss Unity replay/video passed.
See [protocol](position_transport_protocol.md) and [delivery](position_transport_delivery.md).

The bounded delayed-position opt-in replays the original EKF from the sample
time to the current IMU boundary. 20ms-delay flights, zero-delay legacy identity,
and refusal probes are recorded in [the delayed-fusion delivery](delayed_position_delivery.md).
At that stage, physical landing after localization loss remained unsupported.

The subsequent backup-position stopping development passed six predeclared
evidence audits: three fixed-noise stops and one exact repeat, plus two expected
refusals when the backup is unavailable. The tasks remain FAILED; hover is not
a landing. The two position measurements are independently noised simulations,
but share IMU and heading. Actual Unity failed-mission replay and video passed.
See [the recovery protocol](position_recovery_protocol.md) and
[delivery](position_recovery_delivery.md).

The subsequent backup-position emergency-landing development passed seven
predeclared evidence audits: three fixed-noise landings and one exact repeat,
plus three expected refusals for blocked descent, stale depth and backup loss
during descent. All mission statuses remain FAILED. Unity replay and actual
rendered video passed; see [protocol](recovery_landing_protocol.md) and
[delivery](recovery_landing_delivery.md). These are simulated position sensors,
shared IMU and ideal heading/depth on a known flat support plane.

The subsequent new-forest emergency-landing holdout **failed acceptance**. One
case has independently verified contact and motor stop; four valid-scene trials
(including a repeat) did not complete landing, and two scene inputs were invalid.
The original campaign and post-campaign audit correction remain separately archived.
See [the frozen protocol](recovery_holdout_protocol.md) and
[failure analysis and delivery](recovery_holdout_delivery.md). No new Unity acceptance
or generalized forest-recovery capability is claimed.

The subsequent opt-in correction uses a certified original deceleration suffix,
Euclidean coarse occupancy checks and explicit secondary-fault handling. Its
development regression has twelve intended evidence passes: nine landings and
three refusals. An additional early-takeoff refusal caused by a mistaken descent
fixture remains retained, so the original twelve-task campaign is still FAILED;
the corrected single negative fixture has separate source/protocol provenance.
All nine landing tasks remain FAILED missions. Actual Unity replay and a 293-frame
video passed. See [protocol](recovery_revision_protocol.md),
[supplement](recovery_obstacle_protocol.md) and [delivery](recovery_revision_delivery.md).
This used-scene regression does not replace independent acceptance.

The next frozen recovery holdout passed all eleven expected outcomes on three
unseen layouts, new start/goal pairs, noise seeds and fault timing combinations.
It verifies nine simulated landings (one exact repeat) and two refusals using the
unchanged published recovery model. Eighty related tests passed, and actual Unity
replay plus a 279-frame complete video passed after one retained external TLS
failure and a same-source retry. Original fault missions stay FAILED. See
[protocol](recovery_independent_protocol.md) and [delivery](recovery_independent_delivery.md).
This finite same-generator result retains ideal heading/depth, simulated precise
positions and a known flat support plane; it is not G7 or real-flight evidence.

Subsequent used-scene heading-error development passed all nine frozen evidence
cases: eight landings and one joint primary/backup refusal on a shared heading
step. The zero model preserved the complete accepted physical state trace;
the biased repeat was exact. Heading R/NIS and all physical/estimation gates
remained unchanged. Fixed bias persisted in absolute heading error and was not
estimated or subtracted. Unity replay and a 237-frame complete video passed after
activating the existing Editor window. See [protocol](heading_development_protocol.md)
and [delivery](heading_development_delivery.md). Depth remains ideal; this is
scalar heading perturbation, not a magnetometer model or independent acceptance.

The numeric-only heading shadow now removes the parent raw-object deque and uses
bounded numeric timing capture. All 51 related tests and five single-attempt
physical checks passed; the new finite <=5 ms replay/physical callback target was
met. Earlier packed-latency and async failures remain unchanged. This does not
establish long-duration or hard real-time behavior. See the
[allocation protocol](heading_shadow_allocation_protocol.md) and
[delivery](heading_shadow_allocation_delivery.md).

The following single ten-minute paced synthetic stress run **failed**: one
5.860 ms callback overlapped a 5.749 ms generation-2 GC interval, and the
allocation load produced 3864 batches against the declared minimum of 4000.
Memory growth, bounded queues and source refusal checks passed. Only three of
104 normal-worker results were locally usable; 101 refused the local envelope.
An absolute load schedule was added and short-tested after measurement; no
corrected long run or new physical acceptance is claimed. See the
[stress protocol](heading_shadow_stress_protocol.md) and
[failure analysis](heading_shadow_stress_delivery.md).

Opt-in position/IMU curvature initialization then recovered all 104 usable
nominal windows in the retained stress record (legacy: 3 usable, 101 local
refusals). All 20 counterfactuals and 74 related tests passed. Its local envelope
is centered on the new seed; it requires excitation and refuses static/weak
curvature. This is used-data development, without new physics, long-stress or
latency acceptance. The GC issue remains. See the
[initialization protocol](heading_position_seed_protocol.md) and
[development delivery](heading_position_seed_delivery.md).

An opt-in bounded JSONL process passed a conditional GC boundary study: three
single-attempt 180 s arms, 70 related tests, and a physical logging/base pair.
Callback peaks were 15.259 ms inline with parent pressure, 6.708 ms with process
logging but parent pressure, and 0.782 ms with logging/noncritical pressure in
the child. The physical peak was 0.566 ms and all four main traces were byte
identical. Same-process GC is still unresolved; the old ten-minute FAIL remains.
See the [boundary protocol](heading_shadow_gc_isolation_protocol.md) and
[conditional delivery](heading_shadow_gc_isolation_delivery.md).

The declared isolated-workload configuration then passed one ten-minute paced
endurance run: all 120001 callbacks <=0.920 ms, all 104 windows usable and expired,
3316/3316 logs acknowledged, 14 natural logger generation-2 collections, and
sampled memory growth within frozen limits. Ten new audit tests passed; unchanged
runtime tests and the previous physical pair were not counted as rerun. This
reused synthetic input does not resolve same-process primary GC or establish
hard realtime. See the [endurance protocol](heading_shadow_isolated_endurance_protocol.md)
and [delivery](heading_shadow_isolated_endurance_delivery.md).

The unchanged monitor then passed fresh synthetic kinematic input holdout:
285 prescribed window outcomes, five live fault-combination cases, and eight
new generator/audit tests. New turning/tilted/3D motion and noise seeds included
45 correct inconsistent-position refusals and 15 weak-excitation refusals.
All 40005 live callbacks were <=0.894 ms. Common drift stayed a blind spot;
this is neither a new physical-flight acceptance nor real-sensor evidence.
See the [holdout protocol](heading_shadow_holdout_protocol.md) and
[delivery](heading_shadow_holdout_delivery.md).

The optional position-seed/numeric/process-log stack then passed eight formal
plant integration runs in the established known scene: nominal/drift positives,
reference identity/loss invalidation, and correctly unavailable hover controls.
All five monitored/base pairs had identical complete main CSV/control/estimate/
heading traces; the largest shadow callback was 0.8071 ms. Ten new audit tests
passed. These are airborne finite regressions, without new forest holdout,
takeoff/landing, real flight or automatic default activation. See the
[physical protocol](heading_position_physical_protocol.md) and
[delivery](heading_position_physical_delivery.md).

The subsequent fresh-map/noise formal-plant campaign is **FAIL**, retained as such:
20 main flights completed, and all 11 full main-trace pairs were byte-identical,
but two of four scene/noise combinations exceeded the unchanged 0.02 rad local
correction limit in the first window. Six cases failed their availability target;
14 passed. Source faults and weak hover were refused correctly, all logs drained,
and the largest sidecar callback was 0.7923 ms. No retries or threshold changes.
These are local calibration runs in two new known maps, not forest traversal or
automatic default activation. See the [holdout protocol](heading_position_holdout_protocol.md)
and [failure analysis](heading_position_holdout_delivery.md).

An explicitly optional correlated position/IMU initializer now refines the V1
rotation using position-only Markov GLS without heading/truth inputs or a fixed
final gyro bias. Retained-data development passed 40 computations; 78 related
unique tests passed. In 20 new physical runs all required windows, main flights
and 11 complete main-trace pairs passed; largest final correction was 0.001951 rad
and sidecar callback 0.7461 ms. The original formal manifest remains FAIL because
the adapted audit required contradictory old/new center labels. A separate
read-only post-audit fixes only that label assertion and passes, with original
files/source archives intact and no physical retry or numerical threshold change.
Both earlier V1 failures and the unsuccessful free-bias seed prototype remain.
No default activation, new long-pressure certification or forest traversal claim.
See the [algorithm/protocol](heading_position_gls_protocol.md),
[post-audit rationale](heading_position_gls_reaudit.md) and
[delivery](heading_position_gls_delivery.md).

Optional V4 observes the main-delivered position after transport and latches on
missing or invalid scheduled aids before accepting old work. A 134.5 s / 10.5 m
preplanned turning-route study retained six physical runs: four completed, two
refused persistent loss at the unchanged primary 62.105 s stale guard. Both
monitors invalidated at 62.000 s; a returned fix did not auto-rearm. All 41 required
windows and three full five-file main-trace pairs passed; peak sidecar callback
was 1.2188 ms. The original manifest remains FAIL for float-equality and truncated
reference-count audit assumptions; a separate read-only post-audit passes, with
all raw/runtime bytes intact, no retry and no numerical flight threshold change.
99 unique related tests passed. Four-second conclusion expiry still leaves gaps
with the five-second evaluation cadence; no continuous-availability, unknown-map,
automatic recovery or real-flight claim. See the [route protocol](heading_shadow_route_protocol.md),
[post-audit](heading_shadow_route_reaudit.md) and [delivery](heading_shadow_route_delivery.md).

Explicit V5 rebuilding now starts a disjoint monitor record only on a declared
request, after current source/primary/worker admission checks. Old rings/results
are invalidated and the first new 20 s record must pass the existing fit gates;
no primary estimator/controller/certificate reset or automatic rearm occurs.
The frozen five-case known-route study passed directly: 37 required windows,
including ten in the rebuilt record, and all three complete five-file main pairs.
The request at 64 s became locally available at 84.98 s; a request during continued
loss was rejected and the primary still refused at 62.105 s. 105 unique related
tests passed; peak full sidecar callback 0.9152 ms. Task-end pending work was
cancelled and conclusions still expire; no permanent availability or flight
certificate is implied. Source and all attempts retained without retry/post-audit.
See the [rebuild protocol](heading_shadow_rebuild_protocol.md) and
[delivery](heading_shadow_rebuild_delivery.md).

The Unity Viewer now exposes monitor status and an explicit rebuild control for
recorded-sensor recomputation. Aircraft poses remain the committed flight record;
the new monitor record requires its own complete 20 s window. See
[launch instructions and scope](viewer_monitor_recompute.md).

The guarded L2 forest mission can now execute directly behind the Unity Viewer,
with real first-commit preview and acknowledged pause/reset controls. Two new
full flights retained the old complete physical digest; the second actual Editor
check passed. A separate read-only audit fixes timestamp serialization equality,
retaining the first cloud-service FAIL and original second orchestration FAIL.
See [live mission delivery](live_mission_viewer_delivery.md) and
[current priorities](development_direction.md).

An optional screened exact-clearance path and bounded world-identity cache now
preserve all six complete physical/control/estimate/clearance/scene trace files
byte-for-byte. One actual optimized Editor flight passed directly; observed
same-case wall time decreased from 1068.985 to 727.156 s, without changing flight
speed or physical gates. The isolated geometry benchmark improved 10.36x over
four alternating rounds; whole-run timing is a limited historical comparison.
53 unique related tests passed. See the [performance delivery](flight_performance_delivery.md).

The live Viewer also accepts 1–4 ordered prestart waypoints on the existing flight
plane/grid. One actual Editor attempt passed invalid upload, matched new-run
application, server locking after Play, two ordered goals, and complete landing.
All 102241 physical pose rows match the Viewer journal; 5145 actual display frames
were independently paired. Original nested physical/estimation/planning gates
match exactly. 39 unique related Python tests and managed contracts passed.
This is a known-scene task-interface check, with no reachability guarantee from
sanity admission. See [task instructions and scope](operator_task_delivery.md).

A separate low-speed collinear rolling experiment completed the L2 forest with
nine C2 reference splices and unchanged reference/physical gates. Simulation time
decreased from the historical 255.851 s to 201.551 s, while HOVER phase occupancy
halved from 42 s to 21 s. An actual stale-depth injection after a splice produced
the original certified stop and verified-hover response. 13 related tests passed;
both formal trials ran once, with auditor-only repairs against retained records.
This remains a Python experiment with stops at corners, outside the default live
Viewer. See [rolling development delivery](rolling_forest_delivery.md).

Subsequent fixed coverage passed two additional L2 seeds, the existing L1 layout,
and denied-extension fallback. The denied flight exactly retained the old stopped
state digest and pose CSV. The optional live rolling mode also passed an actual
Editor trial with pause/reset, preset-only server rejection, follow camera,
progress/event pairing, and full landing. 58 related Python tests passed; all four
coverage flights and the Editor invocation passed directly. Use
`run_live_mission_viewer.ps1 -RollingStraight`; see [delivery](rolling_viewer_delivery.md).

The subsequent curved-reference foundation builds a tensor Bezier certificate for
the complete reference and all standard stops initiated along it. Independent
power-basis and prefix-free volume-partition checks passed all five fixed record
cases. One formal L2 flight completed four curved and seven straight splices plus
landing in 187.171 s; a mid-curve stale-depth trial passed the family-box guard and
original physical stop/hover gates. 41 related tests passed. Existing live modes
remain unchanged; curves end at rest and coverage is still one known seed/map.
See [curve delivery](curve_certificate_delivery.md).

An explicit prepared state/IMU execution path now reuses validated immutable stage norms and owned RK4 quadrature buffers. Alternating component replay improved about 1.05x with exact state/IMU digests. One actual Editor flight retained all 102241 physical samples and seven complete numeric files; observed RTF was 0.539 and its active join took 83.19 ms. Real-time operation remains unmet; the short profiler window did not improve overall. See [delivery and limits](curve_speed_100_viewer_state_imu_delivery.md).

Independent observed pillar/wide-opening baseline passed one full flight at the 0.5 m/s tier: start/final goal only, 4 x 4 m opening, two intermediate 3 s holds. Both holds followed body-forward FOV refusal. See [delivery and limits](pillar_gate_delivery.md).
