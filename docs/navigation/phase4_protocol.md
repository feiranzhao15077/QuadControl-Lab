# Phase 4 known-map static obstacle protocol

Version 3 frozen before its experiments on 2026-10-19 in configs/autonomy/phase4_known_map.json.
The exact Phase 2/3 hashes pin the existing plant, controllers, sensors and estimator.
Three reachable development maps run in both explicit feedback arms; a separate
braking profile runs in both arms. Five planner rejection cases never arm a plant.
This gate does not replace the independent tasks required by Phase 7.

The chosen first implementation uses 3D six-neighbor A*, exact segment/box tests,
line-of-sight shortcutting and rest-to-rest quintic segments with full stops at
corners. This trades flight time for transparent feasibility checks. It reuses the
existing reference acceleration/jerk limits (0.15 m/s², 0.3 m/s³), with reference
speed restricted to 0.15 m/s. The dedicated braking diagnostic uses a 0.20 m/s continuous velocity ramp with
analytic acceleration/jerk; the shared flight limits remain applicable.

[Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) separates mapping,
path search and B-spline optimization; [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)
provides a more sophisticated optimization alternative. These are architecture
references, not dependencies or copied code. Introducing their optimization stacks
is deferred until the conservative Python baseline is measured.
The pinned source revisions and GPL-3.0 licenses are recorded in phase0_audit.md:
Fast-Planner 41be219fe4ecc43bf0e0c2b42a523f8755ccc0bd and EGO-Planner
bfda51284c8c1b476043255a8145ef925a3778a5. This increment contains original Python
geometry/search code; it does not vendor their implementations.

The authoritative world is SI/ENU axis-aligned closed boxes in a 20 × 20 × 6 m
volume. The visual/simulation vehicle gets a conservative 0.35 m enclosing sphere,
covering 0.25 m rotor centers plus 0.07 m rotor discs, the displayed body and feet.
This is an explicit simulation geometry assumption, not measured hardware.
The planner adds 0.25 m required surface clearance, 0.10 m tracking budget and
0.50 m braking reserve: total box inflation and flight-boundary inset 1.20 m.
Box inflation is deliberately conservative at corners. Touching an inflated box
is blocked. Ground takeoff/landing may use the known ground plane; this exception
does not waive obstacle or horizontal/ceiling clearance checks.

The complete continuous reference line segments, including takeoff/landing, are
checked. No unconstrained spline may cut corners. A separate audit bounds the
actual enclosing sphere along each 1 ms RK4 continuous cubic extension: its Bezier
control hull bounds deviation from the endpoint chord; exact chord/box distance
minus that bound gives a conservative clearance lower bound. This checks every
flight interval, not only recorded 50 Hz samples or waypoints. It is a numerical
continuous-trajectory certificate for the declared simulation interpolation,
not a proof about unknown inter-sample real dynamics. Any margin violation stops
and preserves the experiment without teleporting or inventing collision forces.

```mermaid
flowchart LR
    accTitle: Known-map planning and independent physical audit
    accDescr: One authoritative box map feeds planning, independent continuous collision audit and the display. The controller receives its selected observation source; the viewer never advances the plant.
    world["Authoritative static boxes"] --> inflation["Envelope + clearance + tracking + braking"]
    inflation --> search["3D A* + checked shortcuts"]
    search --> reference["C2 quintic references / full corner stops"]
    reference --> control["Existing outer / inner control"]
    observations["Explicit truth or ESTIMATED observation"] --> control
    control --> plant["Formal Python plant / unchanged RK4"]
    plant --> audit["Every continuous numerical interval"]
    world --> audit
    world --> display["Hashed Unity geometry"]
    plant --> display
```

Phase 2/3 gates remain, with tighter tracking maximum 0.10 m and actual speed
maximum 0.25 m/s for this stage. All three reachable maps must complete in both
arms with zero collision/margin violation, minimum surface clearance >=0.25 m,
path length <=20 m, and planning <=2 s / 20000 expansions. Covariance and source
gates remain unchanged. Block-detour includes takeoff and landing; wide passage
and overflight begin in a stationary hover. The short unpowered ground-contact
part of takeoff is not treated as an obstacle collision.

Braking is verified in an obstacle-free diagnostic: accelerate smoothly to 0.20 m/s,
cruise 1 s, retain 0.05 s reaction allowance, decelerate smoothly over 2.0 s and hold
6 s. From the end of cruise, displacement must remain <=0.50 m and speed must be
<=0.02 m/s for 0.5 s within 5 s. This validates the nominal controlled-stop profile
used for the reserve; arbitrary actuator faults and biased localization are outside
the gate. No unvalidated emergency behavior is inferred from this diagnostic.

Occupied goal, sealed world-spanning wall, insufficient-width passage, blocked
door and an injected exhausted deadline must fail before simulation. The route
blocked case is a static changed map, not online replanning. Save reason, world,
protocol, source snapshot and planning context for each failure. Deterministic
planning repeats must return identical paths. Unity receives the same hashed
geometry used for planning/audit and renders the planned path plus actual states;
actual Editor acceptance checks transformed box bounds against the authority.
Noise, moving obstacles, online sensing, dynamic map updates and full mission
failure handling remain later gates. Do not relax gates after observing results.

Version 1 is preserved in phase4_known_map_v1.json. Its first truth-feedback braking
run failed: displacement 0.520026 m exceeded the 0.50 m reserve, stop dwell finished
at 9.762 s against a 9.500 s deadline, and sampled speed/tracking also exceeded the
new flight gates. The failed acceptance-d2afde87faad438b93c3394a6602ca88 is retained.
Version 2 narrows the operating envelope: planned speed 0.15 m/s, braking diagnostic
reference 0.20 m/s, and actual-speed gate 0.25 m/s. Clearance, tracking, braking
distance/deadline, all gains and covariance settings remain unchanged. This is a
revised lower-speed development protocol; version 1 is not claimed to have passed.

Version 2 is preserved in phase4_known_map_v2.json. Its braking distance passed at
0.346687 m but the complete stop dwell finished at 9.516 s, exceeding the unchanged
9.500 s deadline. The failure remains in acceptance-4007a002cb2b423ebf7a91019cd37db2.
Version 3 replaces the arbitrary symmetric 2.5 s braking ramp with the shortest
quintic velocity-ramp duration from the existing derivative limits:
T >= max(1.875*v/a_max, sqrt((10/sqrt(3))*v/j_max)), rounded up to 0.05 s.
For v=0.20, a_max=0.50 and j_max=0.30 this gives 2.0 s. Acceleration remains
gentle at 2.5 s. Operating speeds, all gates and gains are unchanged from v2.
The jerk-limited stop is planned earlier; no state or velocity is clamped.
