# Level 4: ordered hover inspections and return home

_Frozen before physical runs, 2026-10-21. Development evidence only._

The single vehicle must take off from (-3,-3,2.5), visit inspection-1 at
(-3,1,2.5), inspection-2 at (1,1,2.5), inspection-3 at (1,-3,2.5), return to
the launch XY at 2.5 m, and land with contact dwell and motor decay. Coordinates
are ENU metres. Each of the four targets requires an additional continuous
3 s dwell from accepted control observations, position error <=0.03 m and
speed <=0.02 m/s, after the existing navigator goal-dwell gate. A bad sample
or missing 100 Hz sample restarts that target's dwell. No photographic or
semantic inspection is claimed.

The exact nine irregular trees / 36 shared trunk-canopy boxes, RGB values,
dimensions, seed 2026102104, target order and tolerances are in
`configs/autonomy/forest_level4.json`. The same solids drive depth generation,
continuous collision auditing and Unity rendering. The 20 x 20 x 6 m world,
known flat support plane and 2.5 m cruise height remain inherited.

Keep all Phase 6 v2 operating limits unchanged: 1 ms formal Python physics,
100 Hz inner / 20 Hz outer control, rotor lag, estimator settings, 0.15 m/s
reference speed, <=0.25 m/s actual speed, <=0.10 m tracking error, >=0.25 m
obstacle surface clearance, <=20 m cumulative executed navigation reference,
<=450 s whole mission time and <=2 s per planning attempt. No per-target budget
reset. Vertical takeoff/landing remain separately certified as before.

The extension selects only ordered mission goals after valid dwell, using the
same accepted localization as control. It retains observed cells, certified
free spheres, time, source identity, all committed points, segment count and
executed path length across legs. Only leg-local visited-point hysteresis,
goal-local settle/failed-scan bookkeeping and pending candidate route are reset
so the same measured corridor can be revisited on the return leg. Unknown-map
navigation never receives full geometry or render metadata. The existing
single-goal coordinator's extracted landing hook retains its prior behavior.

Run fresh IDEAL_BENCHMARK and ESTIMATED missions; both must complete all targets
in exact order and land at home. Require >=16 certified local plans and >=2
map revisions. Audit all 1 ms swept intervals, rebuild every observed voxel,
validate source/FSM/corridor provenance and independently reconstruct each
continuous accepted-observation dwell from its recorded samples. Independently
check all physical CSV states throughout each dwell against the same tolerances,
verify landing cannot start before the home dwell, and verify cumulative path
length from recorded certified segments. Failures retain the unchanged stop /
termination policies, but no new fault campaign is claimed.

Stationary scheduler/sensor pose probes are geometry-only preflight; no plant
flight or controller is run, and their candidate routes never enter production.
Pin the specification and numerical/config/viewer source closure before the two
physical missions; preserve failures and source snapshots without overwrites.

Actual Unity 6000.3.15f1 Play Mode must replay the accepted estimated mission
through completed landing. Compare native coordinates/time/geometry and patrol
target, phase and inspection count to each source scene and displayed labels.
Check play/pause/reset/stale/disconnect, natural/audit layers and absence of Unity
physics. Capture all three inspection dwells, return-home phase and terminal
landing. Python remains the sole physical state and simulation-clock authority.

Ideal IMU/position-yaw aiding, known zero biases, static box canopies and ideal
support-plane-filtered finite-FOV volume depth remain explicit limitations.
Realistic GPS/IMU/depth errors, dynamic obstacles and real flight are separate.
Independent Phase 7's 80 tasks remain not started; Level 4 does not count.
