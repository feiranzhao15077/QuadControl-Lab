# Phase 6-5 Assembly Evidence Audit

_Git history, current implementation, tests, and ADR evidence audit for the formal Phase 6 assembly._

---

## 📋 Scope and evidence rules

This audit reconstructs what Phase 6-5 actually implements. It does not treat previous
delivery summaries as proof. Evidence priority is:

1. committed source and tests at the current `main` branch;
2. Git commits that introduced each behavior;
3. approved ADR text in `docs/architecture.md` and `docs/architecture/`;
4. historical handoff text, used only when consistent with the first three sources.

No code, controller parameter, configuration, schema, physical model, or experiment result
is changed by this audit.

## 📚 Audited phase record

| Phase item | Commit | Delivered boundary | Verified evidence | Explicitly not proved |
| --- | --- | --- | --- | --- |
| Phase 6-5-a | `5175616` | `RotorForces + EnvironmentForces -> AggregatedWrench -> core.dynamics.state_derivative()` | Force/torque aggregation, frame ownership, direct agreement with `core.dynamics` | Closed-loop behavior, controller quality, aerodynamic fidelity |
| Phase 6-5-b | `ac14423` | State-aware `DynamicsCallback(step, state_under_test, held_command)` | Exact RK4 stage states, command hold, committed-state sensor semantics, callback clock guard | Motor/plant update semantics, which arrived in the next commit |
| Phase 6-5-c scheduler boundary | `f3272c9` | `PlantInputCallback` once per physics step, held over RK4 stages | One plant update per physics step; identical plant-input object across four stages | Concrete motor/force/dynamics composition |
| Phase 6-5-c formal plant | `be9af08` | `SimulationPlant.advance_input()` and `state_derivative()` | Rotor state advances once; formal force mapping and rigid-body chain; deterministic replay | Controller/observation/mixer closed loop |
| D-064 decision | `08ce84f` | Observation contract and explicit benchmark-only truth mode | Approved ADR and architecture index entry | Estimator or measurement-to-state implementation |
| D-064 contract and adapter | `1a50244`, `aa6bb5b` | `ControllerObservation` and `ObservationAdapter` | Contract validation; invalid observation cannot silently pass; adapter preserves provenance | State estimation; sensor fusion; stale-data policy |
| D-065 decision and contract | `8f798ca`, `0e2f79e` | Independent actuator policy boundary and decision contract | Separate failure categories and explicit decision status | Concrete V1 failure action in the approved ADR text |
| V1 actuator policy | `2f523ac` | `HOLD_LAST_VALID_COMMAND` implementation | Success, first failure, hold, recovery, reset, input immutability | Safety of hold-last or hardware suitability |
| Minimal V1 closed loop | `7003a05` | Observation, controller, mixer, actuator policy, plant, RK4 assembly | One/multi-step execution, reproducibility, policy trigger, source trace, no hidden truth bypass around adapter | Sensor-feedback loop, estimator loop, global stability |
| Phase 6-6-1 runner | `36c6aa7` | Baseline experiment composition and full trace export | Artifact schema and byte-reproducible test outputs | Robustness or stability proof |
| Phase 6-6-1 results | `2feeb93`, `2a730eb` | JSON events/configuration and CSV time series/plot data | Two 10-second runs with recorded provenance | Generalization beyond those two finite scenarios |

## 🔍 Phase 6-5-b scheduler findings

### State-aware RK4 callback

The current scheduler forwards each integrator-provided `state_under_test` to the
dynamics callback. The regression introduced by `ac14423` verifies the scalar nonlinear
ODE `x_dot = x + 1` at `dt = 0.2`; the four received states are exactly:

```text
k1: 0.000
k2: 0.100
k3: 0.110
k4: 0.222
```

This proves state coupling, rather than merely proving four callback invocations. The
formal RK4 therefore evaluates `f(x_stage, held_input)` and does not freeze all four
derivatives at `x_k`.

### Held input

Two zero-order-hold boundaries exist:

- `ac14423` holds the controller command until the next control boundary and passes the
  identical object to all RK4 stages;
- `f3272c9` advances the discrete plant input once per physics step and passes the
  identical resulting `PlantInput` object to all four RK4 stages.

The second boundary is important: the controller command may be held over several physics
steps, while rotor state may advance once on every physics step. Neither changes inside
an RK4 stage evaluation.

### Discrete side effects

Current scheduler order is:

```text
sensor callback on sensor boundary using committed x_k
    -> control callback on control boundary
    -> plant-input callback once per physics step
    -> RK4 dynamics callback four times with one held PlantInput
    -> commit x_(k+1)
    -> SimulationClock.advance() once
```

Sensor and controller callbacks are not called inside RK4. Motor state advances only in
`SimulationPlant.advance_input()`, which the scheduler calls once per physics step. Sensor
bias is not part of the current benchmark loop, and the controller is called only at its
discrete boundary. Tests reject callbacks that attempt to advance the clock.

### Time authority

`SimulationClock` remains the only simulation-time source:

- `time_s` is derived from `step_index * dt_physics_s`;
- callbacks receive `SimulationStep` rather than reading host time;
- sensor, control, plant-input, and dynamics callbacks are checked for unauthorized clock
  advancement;
- executable-source guards reject wall-clock access in `simulation/`.

## 🔗 Phase 6-5-c plant and runner findings

### Actual plant call chain

The current successful control-to-state path is:

```text
ControllerPipeline.step()
    -> Wrench
    -> core.mixer.allocate()
    -> AllocationResult
    -> V1ActuatorPolicy.decide()
    -> RotorCommand
    -> SimulationPlant.advance_input()
    -> FirstOrderRotorModel.step()
    -> RotorState
    -> core.motor.rotor_forces()
    -> RotorForces
    -> SimulationPlant.state_derivative()
    -> simulation.dynamics.RigidBodyDynamics.aggregate_wrench()
    -> core.dynamics.state_derivative()
    -> derivative vector for each RK4 stage
    -> RungeKutta4Integrator
    -> committed QuadState
```

`simulation/dynamics` owns force and moment aggregation, including rotor moment arms. It
delegates Newton-Euler and quaternion equations to `core.dynamics`. `simulation/motors`
owns rotor-state evolution; `core.motor` remains the force/drag mapping authority.

### Runner ownership

The runner creates or receives components, connects scheduler callbacks, records boundary
traces, and delegates advancement to the scheduler. It does not contain:

- controller gains or control laws;
- allocation mathematics;
- motor thrust/torque formulas;
- rigid-body equations;
- RK4 stage equations;
- wall-clock time.

The Phase 6-6-1 experiment module is the composition root that loads frozen parameters,
selects the explicit benchmark observation source, and writes artifacts.

### Actual AllocationFailure policy

The current executable policy is `HOLD_LAST_VALID_COMMAND` from commit `2f523ac`:

| Allocation outcome | History | Decision |
| --- | --- | --- |
| `AllocationResult` | Any | Build and store a new `RotorCommand`; return `ACCEPTED` |
| `AllocationFailure` | Prior valid command exists | Return the same stored command; return `HOLD`; preserve allocation-failure reason |
| `AllocationFailure` | No prior valid command | Return `FAILED` with `command=None` |
| Later `AllocationResult` | After failure | Replace command history and return `ACCEPTED` |

The minimal closed-loop runner fails loudly before plant advance when a decision contains
no command. It does not synthesize zero command or terminate on a hidden branch.

> ⚠️ **Documentation gap:** Approved D-065 at `8f798ca` explicitly says the concrete V1
> action is deferred and does not approve hold-last. The implementation commit and tests
> say hold-last is approved, but no later tracked ADR amendment records that decision.
> Current runtime behavior is unambiguous; its formal ADR evidence chain is incomplete.

## 📍 Observation-interface findings

### Actual IDEAL_BENCHMARK data flow

The Phase 6-6-1 controller input path is:

```text
scheduler committed plant state x_k (true state vector)
    -> QuadState.from_vector(x_k)
    -> experiment observation_factory
    -> ControllerObservation(
           state=<same true-state numerical value>,
           timestamp=SimulationStep.time_s,
           validity=True,
           source=IDEAL_BENCHMARK,
       )
    -> ObservationAdapter.adapt()
    -> ObservationAdapterResult.controller_state
    -> ControllerPipeline.step(state=controller_state)
```

The controller therefore receives a `QuadState` object whose numerical values are the
current committed **true plant state**. It does not receive `ControllerObservation`
directly because the frozen `ControllerPipeline` API was left unchanged.

The adapter is a validating/provenance-preserving bridge, not an estimator. For a valid
observation it returns the observation's exact `state` object as `controller_state`; it
does not reconstruct or filter state.

### Accurate IDEAL_BENCHMARK meaning

D-064 defines `IDEAL_BENCHMARK` as explicitly enabled truth access for benchmark
comparison. Current implementation satisfies the explicit provenance part: the source is
selected in the experiment composition, enforced by `V1ClosedLoopRunner`, written into
simulation metadata, and exported in every baseline artifact.

Its boundary is:

```text
IDEAL_BENCHMARK
    = explicitly labelled ideal full-state truth observation
    != ImuMeasurement feedback
    != sensor fusion
    != state estimator output
    != deployable sensing architecture
    != production observation source
```

No `IdealImu.sample()` call occurs in this closed-loop path. `ImuMeasurement` has no role
in the baseline controller input. No EKF, observer, or other estimator exists. There is
also no implemented measurement-to-observation provider; only the contract and the
stateless `ObservationAdapter` exist.

### Design and implementation provenance

| Evidence | Commit | Meaning |
| --- | --- | --- |
| D-064 approved | `08ce84f` | Allows explicit, logged `IDEAL_BENCHMARK`; prohibits treating it as production sensing |
| Observation contract | `1a50244` | Implements state/timestamp/validity/source |
| Adapter | `aa6bb5b` | Converts valid observation to existing `QuadState` controller input without fallback |
| Closed-loop wiring | `7003a05` | Enforces explicit ideal source and adapter path |
| Baseline composition | `36c6aa7` | Constructs truth-backed observation factory and exports provenance |

### Observation documentation gap

The approved D-064 text lists provider lifecycle states `UNINITIALIZED`, `INITIALIZING`,
`READY`, and `FAILED`. Current `ObservationProviderStatus` implements `UNINITIALIZED`,
`READY`, `STALE`, `INVALID`, and `RESET`, with a transition table. This difference does
not alter the present benchmark path because no provider instance is used, but the ADR
and contract must be reconciled before implementing a real observation provider.

## ⚠️ Open architecture gaps

| Gap | Current impact | Required follow-up |
| --- | --- | --- |
| D-065 still defers the failure action while code uses hold-last | Non-failure baseline runs remain interpretable; failure experiments lack a complete ADR trail | Approve an amendment or design note that records `HOLD_LAST_VALID_COMMAND` and first-failure behavior |
| D-064 provider status names differ from implementation | No impact on explicit ideal benchmark; blocks clean provider lifecycle work | Decide whether the ADR or contract is authoritative, then align them in a separately approved change |
| No measurement-to-observation provider or estimator | IMU cannot drive the controller | Keep IMU-noise closed-loop claims blocked until separately designed and approved |
| No canonical Phase 6 stage index | Phase history is recoverable only from Git and several documents | Proposed location: `docs/simulation/phase6_status.md`; create only after review |

## 🏠 Stage-index disposition

The repository has an architecture ADR index, a pre-implementation handoff snapshot, a
Phase 6 architecture design, and a validation plan. None is a canonical implementation
stage/history index:

- `docs/architecture.md` indexes decisions, not implementation commits;
- `phase6_codex_handoff.md` is a historical handoff snapshot and should not be rewritten;
- `phase6_simulation_architecture.md` is the design authority, not a mutable status log;
- `phase6_validation_plan.md` defines experiments, not delivery history.

Accordingly, this audit does not create a new status-document system or rewrite those
files. If approved, a future compact `docs/simulation/phase6_status.md` should contain the
audited table above and remain the single Phase 6 implementation index.

## ✅ Audit conclusion

Phase 6-5-b and 6-5-c are implemented and structurally tested. The formal plant chain and
minimal ideal-state-feedback benchmark loop are real. The current benchmark is not a
sensor-feedback or estimator-feedback simulation. Two documentation-to-code mismatches
remain open and must not be hidden by later experiment reports.
