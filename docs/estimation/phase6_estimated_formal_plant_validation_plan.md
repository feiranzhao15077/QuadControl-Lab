# ESTIMATED Attitude Inner Loop Formal Plant Validation Plan

_Future verification plan for the D-069 architecture boundary — 2026-09-24; no tests or experiments executed for this document_

---

## 📋 Objective and prerequisites

Demonstrate that an `ESTIMATED` attitude/angular-velocity observation can drive the
existing formal plant through the unchanged controller, mixer, actuator, motor,
dynamics, and RK4 chain while preserving provenance and causality. This is an
information-path experiment, not proof of flight stability or a full-state flight
stack. [D-069](../architecture/D-069-estimated-attitude-formal-plant-boundary.md)
defines the initialization, context, freshness, and source rules to be tested.

The current [estimated comparison harness](../../experiments/simulation/estimated_inner_loop.py)
reports `state_was_integrated=False`; its outputs cannot satisfy the formal-plant
acceptance criteria below. Existing benchmark artifacts remain unchanged.

## 🔎 Required verification

| Area | Future assertion | Existing guard to retain |
| --- | --- | --- |
| Information correctness | At each sensor event, the IMU receives committed `x_k`, `SimulationClock` time, and acceleration evaluated at `x_k` with the input held over the preceding interval | [Scheduler tests](../../tests/unit/test_simulation_scheduler.py), [plant tests](../../tests/physics/test_formal_simulation_plant.py) |
| Initialization | Purely construct initial `PlantInput` from initial rotor/actuator state, then purely evaluate dynamics at `x_0,t_0`; neither operation integrates, advances actuator state, produces a controller output, or creates a hidden step | [Plant assembly tests](../../tests/unit/test_simulation_plant_assembly.py) |
| Specific force | `IdealImu` receives explicit finite World ENU acceleration; body-frame specific force retains gravity sign and frame conventions | [IMU physics tests](../../tests/physics/test_imu_measurement.py) |
| No hidden fallback | ESTIMATED initialization, measurement, freshness, and consumer failures never call or relabel the benchmark provider | [Estimated path regression](../../tests/regression/test_estimated_observation_path.py), [consumer adapter tests](../../tests/unit/test_consumer_observation_adapter.py) |
| Determinism | Fresh instances with identical configuration, fixed seed, and initial state produce identical measurements, observations, commands, and committed states | [Estimated inner-loop regression](../../tests/regression/test_estimated_inner_loop_integration.py), [V1 closed-loop tests](../../tests/physics/test_v1_closed_loop.py) |
| Pure evaluation | RK4 stages and extra acceleration evaluations do not advance sensor, estimator, RNG, clock, logger, controller, actuator discrete state, or any other discrete simulation state; the extra evaluation invokes no integrator, commit, event, or hidden step | [Scheduler tests](../../tests/unit/test_simulation_scheduler.py), [formal plant tests](../../tests/physics/test_formal_simulation_plant.py) |
| Sample identity | Sensor event supplies integer `sample_step_index`; measurement and observation timestamps equal that index times `dt_physics_s` exactly, without rounding or off-grid acceptance | New formal-runner tests required |
| Freshness | At a control event, missing, future-dated, wrong-source, stale, off-grid, or required-field-invalid consumed observations stop the estimated experiment before controller and plant updates | [Consumer requirements tests](../../tests/unit/test_consumer_observation_requirements.py); new runner tests required |
| Benchmark compatibility | Existing `IDEAL_BENCHMARK` runner behavior, explicit source, and persisted artifacts remain unchanged | [V1 closed-loop tests](../../tests/physics/test_v1_closed_loop.py), [baseline regression](../../tests/regression/test_phase6_baseline_experiment.py) |

Future tests must cover coincident and noncoincident sensor/control events, including
the exact accepted freshness boundary `c - s = M - 1` and the first stale boundary
`c - s = M`, where `M = sensor_every_steps`. Check that the held payload carries
the scheduler-supplied integer `s`, that `s` is a scheduled sensor step, and that
`ImuMeasurement.time_s == ControllerObservation.timestamp == s * dt_physics_s`.
Reject an off-grid timestamp without implicit rounding. A missed sensor event only
causes this freshness gate to reject when the observation actually consumed at a
control event is stale; a newer observation may supersede it first. Tests must also
prove that a partial `ESTIMATED` observation is accepted only for
`ATTITUDE_INNER_LOOP`, retains aggregate `validity=False`, and is rejected for
`FULL_STATE_OUTER_LOOP`. A whole-run replay requires reconstructed sensor,
estimator, controller, and plant instances; a sensor bias reset alone does not
rewind its random generator.

## 📏 First Comparison Protocol

Use two separately constructed runs: existing `IDEAL_BENCHMARK` and the proposed
`ESTIMATED_ATTITUDE_LOOP` run mode. Hold initial truth, rotor/actuator state,
reference, configuration hashes, physics/control/sensor periods, seed, environment,
and short duration fixed. Disable measurement noise, bias random walk, and
disturbance. The selected initial condition must permit gravity-dominated estimator
initialization. `ESTIMATED_ATTITUDE_LOOP` must record
`ControllerObservation.source=ESTIMATED`; it must never claim complete position or
velocity validity.

| Recorded evidence | Purpose |
| --- | --- |
| Run mode, observation source, seed, configuration hashes, git commit | Reproducibility and provenance |
| Sensor sample step index, measurement/observation timestamps, control and plant event indices | Event-order, exact-grid, and freshness audit |
| Held-input identity or immutable fingerprint at sensor and RK4 boundaries | Causality and zero-order hold audit |
| World-frame acceleration and IMU specific force | Acceleration lineage and frame audit |
| Observation field validity, aggregate validity, acceptance, age, rejection reason | Partial-observation audit |
| Committed state, attitude geodesic error, body-rate norm | Limited trajectory comparison |
| Allocation failure, actuator decision, rotor saturation, non-finite counts | Plant-chain diagnostics |
| `state_was_integrated=True` for the new run | Distinguish formal plant evidence from the existing fixed-state harness |

No numeric success threshold or flight-performance claim is set by this design
document. Before implementation, the comparison protocol must fix a finite initial
condition and duration and define any settling-like metric exactly. A completed
experiment may report only the behavior of those finite simulation scenarios.

## 🪜 Future Implementation Order

1. Review and ratify D-067/D-068 implementation status and D-069 interface decisions.
2. Add immutable context transport and pure initial/committed-state acceleration
   evaluation, preserving the existing benchmark path.
3. Add experiment-owned `ESTIMATED_ATTITUDE_LOOP` composition and fail-fast
   freshness/source/field checks.
4. Add focused tests for each boundary above; then run the existing regression and
   static checks when implementation is authorized.
5. Run and archive the first matched-condition, short-duration formal-plant
   comparison only after those checks pass.

This plan does not authorize code changes, test execution, experiment execution,
result generation, commit, or push in the current architecture-freeze task.
