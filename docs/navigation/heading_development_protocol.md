# Shared heading noise and fixed-bias development protocol

## 🎯 Frozen scope — 2026-10-28

Characterize the accepted recovery model with a nonideal simulated yaw fix.
Reuse the accepted independent-test scenes as development/regression fixtures;
these are no longer new independent cases. Keep IMU/position noise, controller,
filter equations, Q/R/P0/NIS, precision/pose budgets, timing and physical gates.
The heading observation standard deviation remains 0.002 rad and heading NIS
limit remains 10.83. No calibration from observed flights, bias state, subtraction,
clipping, resampling or filter retuning is introduced.

PX4 documents distinct heading fusion, magnetic bias observability and innovation
checks.[^px4] This experiment only perturbs a scalar simulated heading fix. It
does not implement a magnetometer or PX4's bias estimation/fallback mechanisms.

## 🧪 Nine tasks declared before physical flights

| Profile/task | Heading standard deviation rad | Fixed bias rad | Onset s | Expected evidence |
| --- | ---: | ---: | ---: | --- |
| `heading_zero` | 0 | 0 | 0 | Complete legacy physical-state equality and landing |
| `heading_small` | 0.00025 | 0 | 0 | Landing |
| `heading_medium` | 0.0005 | 0 | 0 | Landing |
| `heading_upper` | 0.001 | 0 | 0 | Landing |
| `heading_combined_seed1` | 0.001 | +0.003 | 0 | Landing |
| `heading_combined_seed2` | 0.001 | -0.003 | 0 | Landing in second retained layout |
| `heading_combined_seed3` | 0.001 | +0.003 | 0 | Landing in third retained layout |
| `heading_combined_seed1_repeat` | 0.001 | +0.003 | 0 | Exact complete physical-state repeat |
| `heading_step_reject` | 0 | +0.05 | 20 | Both filters reject before next control/physics commit |

Noise levels are approximately 0.014°, 0.029°, 0.057°; the combined bias is
approximately ±0.172°. The excessive step is approximately 2.865°.
The first four nonzero profiles share a new PCG64 heading seed to provide a
paired severity comparison. Existing IMU/position RNG streams are untouched.
Exact base case IDs, separate heading seeds and profiles are authoritative in
[`heading_development_v1.json`](../../configs/autonomy/heading_development_v1.json).

Heading error is applied only to emitted heading fixes, at the existing sensor
boundary and after existing white IMU/position noise. Primary and backup filters
consume the same final heading fix. The logged ideal heading is audit-only and
never appended to the estimator packet. A zero or inactive component returns
the identical packet object without rewrapping any float. Nonzero headings wrap
to [-π,π] with atan2(sin,cos). One independent Gaussian draw is used per active
heading fix when its standard deviation is positive; no draw when inactive.

This is an input-error study under known-zero IMU biases, ideal depth, known flat
ground and precise simulated positions. A fixed measurement bias is not estimated
or corrected by this model. Position failover cannot cure shared corrupt heading.
No independent acceptance, real-sensor, G7 or real-flight claim.

## 🔒 Gates and independent checks

Freeze every case, source/config/protocol/audit/test before any physical run.
Execute all nine with at most three workers; retain every failure, no result-based
retry or changed gate. All original mission statuses remain FAILED. Positive
cases must meet all existing estimation gates, including attitude max ≤1° and
RMS ≤0.30°, alongside the existing physical stop/scan/clearance/contact/motor gates.
The filter covariance is not inflated to hide a fixed heading bias.

Independently regenerate every heading draw and bias from physical audit-only
quaternions plus the frozen seed. Check estimator-consumed headings, state-derived
position/velocity/attitude/angular-rate errors and all estimation gates. Reuse
existing raw backup EKF, map/certificate and physical landing audits. Zero heading
must match the full prior `independent_1_38` state digest and every physical sample.
The repeat must match the complete new physical-state digest.

For the 20 s step, independently replay primary and backup filters through the
same recorded IMU/heading data and their respective position fixes. Require both
heading innovations to exceed the unchanged NIS threshold, both filters INVALID,
no position failover, no control/physics commit at or after rejection, and exact
legacy physical prefix until the rejected boundary. The numerical experiment
terminates airborne; do not call it hover, landing or safe continued flight.

Preselect `heading_combined_seed1` for actual Unity failed-mission replay and
complete video only if its physical audit passes. Preserve external rendering
errors and keep the same source if a rendering retry is necessary; rendering
cannot override failed physical evidence.

```mermaid
flowchart LR
    accTitle: Shared perturbed heading boundary
    accDescr: Sensor-only heading perturbation feeds both primary and backup filters; the ideal reference is retained only for offline audit.
    sensor[Simulated heading fix] --> error[Seeded noise and declared bias]
    error --> primary[Primary filter]
    error --> backup[Backup-position filter]
    sensor -.-> audit[Offline audit only]
```

```powershell
.venv\Scripts\python.exe -m tools.accept_heading_development --workers 3 --output-root <new-root> --baseline-root <accepted-independent-campaign>
```

[^px4]: PX4, [Using PX4's Navigation Filter (EKF2)](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf), consulted 2026-10-28.
