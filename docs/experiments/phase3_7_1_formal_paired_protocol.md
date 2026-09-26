# Phase 3.7.1 formal paired experiment protocol

Status: experiment decisions frozen for review on 2026-09-26. This document defines the first formal pair; it does not report a run or authorize a performance claim. The [metric definitions](phase3_7_1_metric_definitions.md) and [pre-run checklist](phase3_7_1_pre_run_checklist.md) are part of this protocol.

This document narrows the earlier [Phase 3.3 architecture protocol](phase3_formal_paired_experiment_protocol.md) to the first executable scenario. That document's earlier “writer absent” and “execution blocked” status statements describe its historical review point; the runtime boundary is now at commit `043f97d`.

## Research question

Under one fixed simulated plant, controller, reference, and numerical configuration, how does replacing `IDEAL_BENCHMARK` truth observation with the noiseless `ESTIMATED_ATTITUDE_LOOP` IMU–estimator observation change the **recorded closed-loop plant trajectory**? The unit of comparison is one matched pair, not two independently configured baseline runs. This is a finite simulation comparison of observation sources; it does not compare controllers, rank estimators, establish robustness or stability, or support a hardware claim.

## First pair definition

| Item | Frozen value |
| --- | --- |
| Scenario | `BaselineScenario.ATTITUDE_STEP` through `load_paired_config` and `build_paired_experiments`; do not use the standalone baseline CLI as an arm |
| Initial vehicle state | `build_initial_state(config)`: stationary, level, zero body rate and velocity, altitude `1.0 m` |
| Initial actuator state | Both plants receive the same hover rotor speed squared from `_build_plant`; first held input comes from that rotor state |
| ESTIMATED initialization | Fresh `UNINITIALIZED` `MinimalAttitudeEstimator`; only the t0 `IdealImu` sample may initialize it; IDEAL has no estimator |
| Reference | Fixed `AttitudeReference` from the first control event: `+10°` roll, zero pitch and yaw; same collective thrust `mass × gravity` on both sides |
| Environment | Exact `NoDisturbance`; no wind or injected force/torque |
| Sensor | `IdealImu` with gyro noise, accelerometer noise, and bias random walk all zero; no alternative sensor model |
| Actuator | Shared `V1ActuatorPolicy`, mixer, motor mapping and initial rotor state; configured first-order rotor time constant `tau_m_s = 0.0` |
| Integrator | Fixed-step RK4 with the same quaternion renormalization setting |

```mermaid
flowchart LR
    accTitle: First Formal Paired Run
    accDescr: One frozen configuration creates two independent but matched arms. Their observation sources differ, while the controller and plant configuration remain the same.

    config["One paired configuration"] --> ideal["IDEAL truth observation"]
    config --> estimated["ESTIMATED IMU and estimator"]
    ideal --> controller["Matched controller, mixer and actuator"]
    estimated --> controller
    controller --> plant["Matched plant and RK4"]
    plant --> writer["Formal result writer"]
```

## Pairing and timing

- **Seed count:** one. **Seed list:** `[0]`. With noise and disturbance disabled, this is a deterministic pair and provides no sampling basis for statistical inference.
- **Pairing rule:** create fresh IDEAL and ESTIMATED arms from the same `PairedExperimentConfig`; use the same seed, state builder, plant and controller parameters, reference, and `SimulationSpec`. Execute both through one `PairedRunner.run_formal()` call. The sole independent variable is `observation_source` (`IDEAL_BENCHMARK` versus `ESTIMATED`). The sensor and estimator are components of the ESTIMATED source, not additional manipulated variables.
- **Physics dt:** `0.001 s`; **control dt:** `0.01 s`; **sensor dt:** `0.01 s`; **horizon:** `10.0 s`. The expected complete record is 10,000 committed physics steps per arm. Event counts are checked against the scheduler and artifact rather than inferred from wall time.
- **Order:** IDEAL arm, then ESTIMATED arm, as locked by the paired runner. No retry, fallback, parameter adjustment, or use of one arm's final state to initialize the other.
- **Failure:** a rejected observation, source transition, invalid descriptor, source/provenance change, or failed writer validation invalidates the pair. Keep the failure artifact and do not compute the successful-pair metrics.

## Reproducibility identity

The runtime-code baseline commit is `043f97d7e3314874b2ba0bc7b234c1be3f57a93b`. Formal execution must use the clean **protocol-snapshot commit** descended from that baseline, with no runtime Python change. Its exact HEAD is captured by the formal descriptor and artifact; the protocol cannot embed its own commit hash. For this scenario and seed, read-only descriptor construction against the baseline produced the fixed configuration and runtime-source identities:

```text
experiment_id       = phase3-paired-attitude_step-f10822c4aecb
configuration_hash  = f10822c4aecb63b6f82951f36aa875f9f71d7d6bdd9075be561bac31922c9eca
code_tree_sha256     = de9fc41406cf259c6d4711159343c890ded41668c66f87f679c8e44cc2fbbec0
```

The environment fingerprint is Python `3.11.9`, platform `Windows-10-10.0.26200-SP0`, NumPy `2.4.6`, PyYAML `6.0.3`, SciPy `1.17.1`; its SHA-256 is `0516ce2dc933ab35924288ea47ec47b662d9c2f6459932ac62656a1aae0f6c41`. A changed runtime Python tree, configuration hash, or environment fingerprint requires review before this protocol is reused. The formal preflight must see the exact protocol-snapshot HEAD, a clean Git worktree, and tracked runtime source.

## Output and interpretation boundary

The output schema is exactly one `manifest.json` and two arm files, `IDEAL_BENCHMARK.json` and `ESTIMATED_ATTITUDE_LOOP.json`, as written by `FormalResultWriter`. Keep the artifact outside the source checkout. Verify metadata, descriptor parity, status, observation source, source transitions, and zero fallback before applying the [predeclared metrics](phase3_7_1_metric_definitions.md). Do not create a plot, settling-time claim, stability claim, or comparison ranking from this protocol alone.

The Phase 3.7.0 HOVER smoke artifact verifies execution plumbing only; it is **not** an observation of this `ATTITUDE_STEP` pair and is excluded from the metric population.
