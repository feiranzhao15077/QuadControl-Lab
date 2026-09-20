# Phase 6-6-2 Deterministic Robustness Implementation Plan

_Proposed finite-scenario experiment plan; no Phase 6-6-2 experiment has been executed._

---

## 🎯 Objective and interpretation boundary

Phase 6-6-2 will measure how the existing formal closed loop responds to a small,
predeclared set of deterministic initial-condition, reference, and optional external-input
variations. It will not modify controller gains, baseline configuration, physical models,
integrator, scheduler, or observation semantics.

Permitted result language:

- finite-scenario simulation observation;
- bounded response within the tested condition;
- no allocation failure observed in the tested run.

Prohibited result language:

- globally stable or unstable;
- robustness proven;
- guaranteed convergence;
- safe for hardware or flight.

## 🔐 Frozen execution conditions

| Item | Frozen Phase 6-6-2 value |
| --- | --- |
| Controller gains and limits | Existing baseline, unchanged |
| Vehicle and simulation configuration | Existing files and hashes, unchanged |
| Integrator | Existing fixed-step RK4 and quaternion guard |
| Scheduler | Existing state-aware scheduler and discrete plant-input boundary |
| Motor model | Existing `tau_m_s = 0.0` quasi-static baseline |
| Observation | Explicit `IDEAL_BENCHMARK`; truth-backed and logged as such |
| Estimator and sensors | No estimator; IMU does not feed controller |
| Actuator policy | Current executable `HOLD_LAST_VALID_COMMAND`, explicitly recorded |
| External aerodynamics | None; no wind, drag extension, or ground effect |
| Randomness | Baseline seed recorded; no stochastic input enabled |
| Duration and rates | Existing Phase 6-6-1 baseline values unless this plan is amended before execution |

Every case is one-factor-at-a-time. Combined perturbations are outside this stage.

## 📚 Proposed experiment matrix

### Family H — Hover initial-condition offsets

Reference hover state is position `[0, 0, 1] m`, identity attitude, zero velocity, and zero
body rate. The attitude reference remains identity and collective thrust remains the same
frozen baseline value.

| Case | Single variation | Fixed value | Purpose |
| --- | --- | --- | --- |
| H-00 | None | Existing hover baseline | Same-commit comparison anchor |
| H-PX | Initial `x` | `+0.10 m` | Confirm translational-offset behavior without a position controller |
| H-PY | Initial `y` | `+0.10 m` | Check the orthogonal horizontal offset independently |
| H-PZ | Initial `z` | `+0.10 m` from `z_ref = 1.0 m` | Observe altitude-offset behavior without an altitude controller |
| H-AR | Initial roll | `+2 deg` | Observe inner-loop recovery and induced translation |
| H-AP | Initial pitch | `+2 deg` | Observe the corresponding pitch response |
| H-WX | Initial body roll rate | `+0.10 rad/s` | Observe rate-loop damping response |
| H-WY | Initial body pitch rate | `+0.10 rad/s` | Observe the orthogonal rate response |

Position and altitude offsets are not expected to return to the baseline reference because
the V1 loop intentionally excludes position and altitude controllers. Their value is to
document the current architecture's finite-scenario behavior, not to demand missing outer
loops.

### Family A — Attitude-step amplitude variations

All cases retain the Phase 6-6-1 level initial state and fixed collective thrust. Only the
constant positive roll reference changes.

| Case | Roll reference | Relationship |
| --- | ---: | --- |
| A-05 | `5 deg` | Below baseline |
| A-10 | `10 deg` | Existing Phase 6-6-1 baseline |
| A-15 | `15 deg` | Above baseline |

The same gains, limits, duration, and sampling rates apply to all three cases. Saturation or
allocation failure is evidence to record, not a reason to reduce the requested angle.

### Family D — Optional deterministic external input

The current plant already accepts an injected `EnvironmentModelProtocol` that returns
`EnvironmentForces` in World ENU force and Body FLU torque. Therefore one optional
prescribed-input case can be implemented without modifying `simulation/environment` or
adding an aerodynamic model:

| Case | Input | Window | Conditions |
| --- | --- | --- | --- |
| D-FX | Constant `+x_w` force equal to `0.05 * m * g`; zero torque | `1.0 <= t < 1.1 s` | Experiment-local deterministic provider; zero outside window |

This is an exogenous wrench schedule, not wind, drag, ground effect, or a real disturbance
model. It should be implemented only if the reviewer approves this exact interpretation.
Family H and Family A do not depend on Family D.

## 📊 Frozen metric definitions

All peak and final metrics are computed from full-resolution `timeseries.csv`. Allocation
event counts come from `events.json` so a held status is not counted once per physics
substep. `plot_data.csv` is visualization-only and must not be used for metrics.

### Common definitions

Let the complete-state attitude and reference quaternions be normalized `q(t)` and
`q_ref`. Define quaternion attitude error as:

```text
e_att(t) = 2 * acos(clip(abs(dot(q_ref, q(t))), 0, 1))
```

This is sign-invariant under `q` and `-q`. Define body-rate magnitude as:

```text
omega_norm(t) = sqrt(wx(t)^2 + wy(t)^2 + wz(t)^2)
```

The following event semantics remain separate:

- allocation failure count: number of `AllocationFailure` control events in `events.json`;
- motor limiting count: number of physics rows with `motor_state_limited = true`;
- controller saturation: reported independently from control events;
- physical/model errors: reported as invalid or failed runs, not converted to saturation.

### Hover-family metrics

Use fixed hover references `z_ref = 1.0 m`, `x_ref = 0`, `y_ref = 0`, and identity
attitude for every H case.

| Metric | Frozen definition | Source |
| --- | --- | --- |
| Maximum altitude error | `max_t abs(z(t) - z_ref)` | `timeseries.csv` |
| Final altitude error | `abs(z(t_final) - z_ref)` | `timeseries.csv` |
| Maximum horizontal displacement | `max_t sqrt((x(t)-x_ref)^2 + (y(t)-y_ref)^2)` | `timeseries.csv` |
| Maximum attitude error | `max_t e_att(t)` | `timeseries.csv` |
| Maximum body rate | `max_t omega_norm(t)` | `timeseries.csv` |
| Allocation failure count | Count `AllocationFailure` events | `events.json` |
| Motor limiting count | Count rows with motor limiting | `timeseries.csv` |
| Quaternion pre-normalization error | Maximum recorded pre-normalization error | `timeseries.csv` |

An optional diagnostic may also report horizontal travel relative to each case's own
initial position, but it must not replace the fixed-reference displacement above.

### Attitude-step metrics

| Metric | Frozen definition | Source |
| --- | --- | --- |
| Final attitude error | `e_att(t_final)` | `timeseries.csv` |
| Peak attitude error | `max_t e_att(t)` after the first integrated sample | `timeseries.csv` |
| Roll overshoot | For these positive pure-roll cases only: `100 * max(0, max_t(phi(t)) - phi_ref) / phi_ref`, with `phi(t)` extracted continuously in the nonsingular small-angle range | `timeseries.csv` |
| Settling-time-like metric | Earliest `t` after which `e_att` stays within `max(0.02 * abs(phi_ref), 0.5 deg)` through the final sample; `null` if never satisfied | `timeseries.csv` |
| Maximum body rate | `max_t omega_norm(t)` | `timeseries.csv` |
| Maximum altitude loss | `max(0, z(0) - min_t z(t))` | `timeseries.csv` |
| Maximum horizontal displacement | `max_t sqrt((x(t)-x(0))^2 + (y(t)-y(0))^2)` | `timeseries.csv` |
| Allocation failure count | Count `AllocationFailure` events | `events.json` |
| Motor limiting count | Count rows with motor limiting | `timeseries.csv` |

No metric or tolerance may be added after viewing experimental outcomes without a reviewed
plan revision. The settling band above is frozen before execution.

## 💾 Artifact contract

Every case must continue to produce:

| Artifact | Required content |
| --- | --- |
| `experiment.json` | Exact case definition, all frozen inputs, source hashes, seed, Git commit, observation source, interpretation limit, and computed metric summary |
| `events.json` | Observation, control, allocation, and actuator-policy events with simulation timestamps |
| `timeseries.csv` | Full-resolution state, control, rotor command/state, allocation status, observation provenance, and numerical-health fields |
| `plot_data.csv` | Deterministically downsampled plotting fields only |

Metrics must be reproducible from `timeseries.csv` and `events.json`. The
`experiment.json` summary is a cached report, not an independent data source.

## ⚙️ Proposed implementation changes

No implementation occurs in this planning task. If approved, the expected file scope is:

| File | Planned responsibility |
| --- | --- |
| `experiments/simulation/artifacts.py` | Extract reusable deterministic CSV/JSON export from the Phase 6-6-1 runner without changing artifact meaning |
| `experiments/simulation/metrics.py` | Implement only the frozen formulas in this plan |
| `experiments/simulation/deterministic_robustness.py` | Declare the approved matrix, construct each case, and invoke the existing V1 closed loop |
| `experiments/simulation/baseline.py` | Minimal refactor to consume shared export helpers; existing baseline bytes and semantics must remain regression-protected |
| `tests/regression/test_phase6_deterministic_robustness.py` | Verify scenario identity, metric formulas, provenance, artifact completeness, and deterministic replay |
| `results/phase6_deterministic_robustness/**` | Generated only after implementation review authorizes formal execution |

No change is expected in `controllers/`, `core/`, `configs/`, `simulation/integrator`,
`simulation/scheduler`, `simulation/dynamics`, `simulation/motors`, or
`simulation/environment`.

## 🔄 Proposed implementation sequence

1. Freeze reviewer-approved case IDs and numeric perturbations from this document.
2. Extract artifact writing behind regression tests that prove Phase 6-6-1 outputs do not
   change semantically.
3. Implement metric functions with hand-constructed time-series tests before scenarios.
4. Implement Family H and Family A scenario construction.
5. Implement Family D only if its experiment-local force schedule is explicitly approved.
6. Run targeted regression tests, full `pytest`, `ruff`, and `mypy`.
7. Stop for implementation review before running the formal 10-second matrix.
8. After separate execution approval, run from a clean committed revision and record that
   exact commit in every artifact.

## ✅ Acceptance criteria

Implementation is ready for experiment execution only when:

- all cases use the existing V1 closed loop and explicit `IDEAL_BENCHMARK` source;
- controller/config/model/integrator/scheduler diffs are empty;
- case definitions and metrics exactly match this plan;
- the four required artifacts are generated in short-duration tests;
- same commit, seed, and input produce byte-identical artifacts;
- full-resolution sources reproduce every metric summary;
- no report labels a finite result as a stability or robustness proof.

## 🚫 Explicit non-goals

Phase 6-6-2 will not implement or run:

- IMU random-noise sweeps or gyro-bias Monte Carlo;
- allocation-failure or motor-failure injection;
- broad parameter sweeps;
- controller retuning or gain scheduling;
- estimator, EKF, observer, or sensor-to-state reconstruction;
- GPS, magnetometer, or barometer models;
- wind, drag, ground effect, or new aerodynamic models;
- motor-lag sensitivity, which remains a separate experiment family;
- production-sensing claims from `IDEAL_BENCHMARK` results.

## 📍 Decisions requested before implementation

1. Approve or revise the exact H and A matrix values.
2. Approve or defer optional D-FX as an experiment-local prescribed wrench.
3. Decide whether to add the proposed canonical `docs/simulation/phase6_status.md` index.
4. Separately reconcile the D-065 hold-last documentation gap before any failure-focused
   experiment.
5. Separately reconcile D-064 provider lifecycle names before implementing a real provider.

This plan stops before code changes and before all Phase 6-6-2 experiment execution.
