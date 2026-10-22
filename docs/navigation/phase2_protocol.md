# Phase 2 truth navigation protocol

Frozen before the first experiment, 2026-10-19. The executable protocol is
`configs/autonomy/phase2_truth_navigation.json`; each run stores its exact hash and
source snapshot. All failures remain in independently named result folders.

Python retains the formal SimulationRunner, SimulationClock, RK4, SimulationPlant,
motor-force mapping, allocation, and existing position/attitude/rate controllers.
The new assembly calls the outer loop every 50 physics steps and the inner loop
every 10 steps, from observations of committed states. Feedback is explicitly
IDEAL_BENCHMARK / TRUTH_NAVIGATION; no estimated-navigation result is claimed.

Reference position, velocity and acceleration are provided together, as in the
[reviewed PX4 setpoint boundary](https://github.com/PX4/PX4-Autopilot/blob/9ad42167e0943715fc0b27cec8e06a74aa73ba44/src/modules/mc_pos_control/PositionControl/PositionControl.cpp).
This is an interface reference; no PX4 implementation is copied or installed.
Quintic rest-to-rest segments bound reference speed, acceleration and jerk
analytically. They are controller inputs, never vehicle state updates.

The independent outer-loop configuration retains the baseline proportional and
derivative gains. Integral ratios are explicitly zero for this ideal, disturbance-free
benchmark to avoid carrying accumulated error between scheduled flight segments.
Reference speed is 0.25 m/s and acceleration is 0.15 m/s², reserving margin below
the accepted operating limits of 0.5 m/s and 0.5 m/s². The 15° tilt limit is enforced
by the existing force-composition boundary. Inner-loop gains and historical files
remain unchanged. Rotor lag is explicitly 20 ms, a simulation assumption.

Four unilateral spring/damper landing pads apply forces and moments through the
existing environment interface, including tangential friction. The frozen pad
geometry, stiffness and damping are simulation design assumptions, not measured
hardware. Static preload is m*g/k; RK4 integrates motion through contact. There is
no post-integration position/velocity clamp or touchdown teleportation. A half-step
contact comparison must agree in final position within 1e-4 m. Motor shutdown occurs
only after sustained contact and low velocity; remaining contact settling is integrated.

The four development scenarios are offset hover, vertical takeoff/landing, one
diagonal waypoint, and takeoff with three horizontal legs followed by landing.
Holds at each arrival last six seconds (20 seconds for offset hover). The final
two seconds of each hold must have arrival error <=0.15 m, speed <=0.10 m/s,
and hover RMS error <=0.10 m. Across armed flight: tracking RMS <=0.15 m,
maximum error <=0.35 m, speed <=0.5 m/s, acceleration <=0.5 m/s², tilt <=15°,
and attitude error <=5°. Contact acceleration is excluded from the airborne limit
and logged separately; reference acceleration/jerk are checked independently.

Initial landing contact speed must be <=0.15 m/s and pad penetration <=0.01 m.
Allocation failures are rejected immediately, with an explicit failed experiment;
no held or fabricated command is called a successful task. Continuous command or
actuator saturation must remain <=0.20 s. Landing requires a 0.5 s contact dwell
with vertical speed <=0.05 m/s before motor shutdown, followed by settled contact.
Run metrics, control events, all physics states and selected original display
samples are retained. A repeated short deterministic run must be bit-identical.

These limits target slow, ideal simulated motion with no obstacles. They are
engineering acceptance choices made before viewing results, not a stability proof,
sensor validation, obstacle-clearance guarantee, or evidence of real flight safety.
