# QuadControl Lab — Validation Summary

*Index of existing Phase 6 evidence; this document does not regenerate or alter experiment artifacts.*

---

## 🗂️ Evidence index

| Phase | Validation family | Existing evidence |
| --- | --- | --- |
| 6-6-1 | Hover baseline | [`hover/experiment.json`](../../results/phase6_baseline/hover/experiment.json), [`hover/timeseries.csv`](../../results/phase6_baseline/hover/timeseries.csv) |
| 6-6-1 | Attitude-step baseline | [`attitude_step/experiment.json`](../../results/phase6_baseline/attitude_step/experiment.json), [`attitude_step/timeseries.csv`](../../results/phase6_baseline/attitude_step/timeseries.csv) |
| 6-6-2a | Deterministic initial-condition and reference matrix | [`phase6_deterministic_robustness/`](../../results/phase6_deterministic_robustness/) |
| 6-6-2b | Deterministic in-flight torque disturbance | [`phase6_deterministic_disturbance/`](../../results/phase6_deterministic_disturbance/) |
| 6-6-7c | ESTIMATED attitude inner-loop assembly | [`observation_inner_loop.py`](../../experiments/simulation/observation_inner_loop.py), [`estimated_inner_loop.py`](../../experiments/simulation/estimated_inner_loop.py), [`integration tests`](../../tests/regression/test_estimated_inner_loop_integration.py) |

## 🧪 Phase 6-6-1 baseline

The baseline family contains the formal V1 closed-loop runner cases:

- Hover baseline.
- Fixed-reference attitude step baseline.

The persisted `experiment.json` files explicitly record `observation_source = IDEAL_BENCHMARK`. These are benchmark/control-chain records, not evidence that the controller is driven by an estimator.

## 📐 Phase 6-6-2a deterministic robustness matrix

The existing matrix covers the fixed scenarios `H-00`, `H-AR`, `H-AP`, `H-WX`, `H-WY`, `A-05`, `A-10`, and `A-15`. It varies finite deterministic initial attitude/rate conditions and attitude-step references without retuning gains or changing the physical model.

The full-rate artifacts are the source for peak/final metrics and event files are the source for event counts. The runs record finite values with no observed allocation failure or motor-state limiting in the indexed scenarios.

These observations are bounded statements about the tested finite scenarios only. They do not prove global stability, robustness, or convergence.

## 🌀 Phase 6-6-2b deterministic disturbance

The existing disturbance family contains `T-00`, `T-PP`, and `T-RP`. It injects deterministic body-frame torque through the approved environment-force interface while keeping controller gains, physics, scheduler, integrator, and observation source fixed.

The indexed runs record no allocation failure or motor-state limiting and provide finite-scenario response evidence. They do not establish a general disturbance-rejection guarantee.

## 🧭 Phase 6-6-7c estimated attitude inner loop

The estimated path is verified as an explicit production path up to the unchanged attitude/rate controller boundary:

```text
IdealImu
  → ImuMeasurement
  → MinimalAttitudeEstimator
  → ControllerObservation(source=ESTIMATED)
  → ConsumerObservationAdapter(ATTITUDE_INNER_LOOP)
  → ControllerPipeline
```

The current evidence is code and regression tests, not a persisted numeric flight-result directory. The experiment helper intentionally reports `state_was_integrated = false`; therefore it must not be presented as estimated full-plant flight performance.

## ⚠️ Interpretation limits

- All conclusions are limited to the named scenarios and committed artifacts.
- `IDEAL_BENCHMARK` and `ESTIMATED` are distinct provenance classes and are not silently interchangeable.
- The minimal estimator supplies attitude and body angular velocity only.
- No indexed experiment demonstrates position hold, altitude hold, GPS navigation, sensor fusion, EKF performance, or real-aircraft behavior.

