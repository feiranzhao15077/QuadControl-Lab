# Phase 3.7.8 Layer B Full-Loop Mechanism Validation Protocol

_Protocol freeze only. No Layer B replay, result, or mechanism calculation is authorized by this document._

---

## Scientific question and evidence boundary

Layer B instruments the **ESTIMATED_ATTITUDE_LOOP** side of the fixed Phase 3.7.2 `ATTITUDE_STEP` run. It asks, separately: (B-1) whether the actual measured specific-force direction conflicts with truth-derived up direction; (B-2) whether the executed estimator correction follows the frozen formula and has a persistently negative cumulative roll contribution; and (B-3) whether that contribution is the larger of the two *signed cumulative* terms in the estimator roll-error budget. Layer A's controlled-input result is `SUPPORTED`; Layer B must establish its own gates before interpreting full-loop data.

```mermaid
flowchart LR
    accTitle: Layer B Evidence Gates
    accDescr: Parent replay equivalence gates three separate mechanism judgments before a final status can be assigned.
    parent["Parent artifact identity"] --> equivalence{"Full-horizon equivalence"}
    equivalence -->|pass| inputs["B-1 Input assumption"]
    inputs --> correction["B-2 Correction mechanism"]
    correction --> budget["B-3 Roll error budget"]
    budget --> status["Final status"]
    equivalence -->|fail| blocked["Interpretation blocked"]
```

This protocol does not estimate the counterfactual effect of disabling correction, the causal share of IDEAL-versus-ESTIMATED vehicle trajectory separation, general estimator quality, or behavior with noise, disturbance, or hardware. No criterion may be changed after replay data are observed.

## Parent identity and runtime

The immutable parent is `phase3-paired-attitude_step-f10822c4aecb`, protocol commit `cf13a880b1a94fefc6483f9084baf0cda9e85301`, configuration SHA-256 `f10822c4aecb63b6f82951f36aa875f9f71d7d6bdd9075be561bac31922c9eca`. Bind all three parent files by their **raw-file** SHA-256:

| Parent file | SHA-256 |
| --- | --- |
| `manifest.json` | `98c1dd2d861adccd6633a7fc2a8644614e29e517e6e79e390fadc47db8b5e8a7` |
| `IDEAL_BENCHMARK.json` | `ace54199fc8b9e65c45bc8f037def161e2092dc25d988446e6b58cd3cb0dfd53` |
| `ESTIMATED_ATTITUDE_LOOP.json` | `4a2fe35e45112cd7a59acf681dd794cc0abd47c4de8baac085201f6cd8e88951` |

The parent ESTIMATED metadata records `code_tree_sha256=de9fc41406cf259c6d4711159343c890ded41668c66f87f679c8e44cc2fbbec0`, `initial_state_hash=cc055876615127f10b0c06262b3bec44fb304195ed73c523bb336e45718d5c8d`, `plant_hash=f63b7dfab1d79fd8312a9bab75bb463ba0f369fd5407cd6d9e8759b5e33696a3`, `controller_hash=65034c1377c7cb77281f9fd5b6c4f2da64848602ad65e28475cb8da5414aba17`, `actuator_hash=6f532d0fb05424a9f37a2f6f580bc99726c3620204df039d407218265064be50`, and `reference_hash=c20223ff4167912bbccac49a02affdbba670ca8bb9a0e5777b3b5ec1ddfacff4`. These are parent identity checks, not recomputed from a later checkout.

Parent environment: Python `3.11.9`, platform `Windows-10-10.0.26200-SP0`, NumPy `2.4.6`, PyYAML `6.0.3`, SciPy `1.17.1`. The Layer B environment fingerprint must be recorded and compared to this parent fingerprint before replay. A different fingerprint blocks the claimed same-environment replay; no tolerance is inferred from trajectory similarity.

| Fixed condition | Value |
| --- | --- |
| Scenario/reference | `ATTITUDE_STEP`, +10° roll |
| Seed/horizon | `0`, `10 s` |
| Physics/sensor/control period | `0.001 s` / `0.01 s` / `0.01 s` |
| Noise/bias/disturbance | None / none / none |
| Assembly | Same initial state, plant, controller, mixer, actuator, RK4, scheduler, estimator parameters and reference as parent ESTIMATED side |
| Only addition | Read-only diagnostics; no additional sensor, dynamics, estimator, or controller calls |

## Full-horizon equivalence gate

Compare the complete 10,000-row parent **ESTIMATED** trajectory with a replay projection onto the parent's exact field set, in row order. Every nested member is included; no sampling or subset chosen after viewing replay data. The 20 parent row keys are:

`actuator_command`, `angular_velocity`, `angular_velocity_truth`, `attitude`, `attitude_truth`, `controller_input_validity`, `controller_output`, `failure_state`, `mixer_output`, `observation_age`, `observation_source`, `observation_timestamp`, `sample_index`, `source_mode`, `state_index`, `step_index`, `time`, `timestamp`, `truth_state_index`, `truth_timestamp`.

Also compare the complete `initialization` object and complete `audit` object, including `fallback_count`, `rejection_count`, `invalid_observation_count`, `source_transition`, failure fields, and status; compare the complete `experiment` object. Check 10,000 physics rows, 1,000 non-null control/observation consumptions, exact source and validity, and the parent success/failure counts. Compare the fixed configuration/plant/controller/actuator/initial/reference hashes in metadata. Parent `experiment_id`, `commit_hash`, `git_revision`, and `code_tree_sha256` identify the old execution and must be retained as **parent fields**; the new instrumentation commit and code tree have distinct replay fields and are not asserted equal to the old commit.

Comparison is recursive and type-sensitive. JSON null, Boolean, string, integer, object keys, array length/order, and all nested control/mixer/actuator values require exact equality. Numeric JSON values require exact parsed finite decimal equality, with no absolute/relative tolerance; integer and noninteger JSON types must not be interchanged, and signed zero must retain its sign. This permits equivalent numeric spellings such as `0.01` and `1e-2` without accepting a changed number. Raw JSON bytes are not compared because the replay envelope and serializer may add diagnostics or choose a different equivalent number spelling. Missing, extra, or nonfinite values in the **parent projection** fail. A failure blocks all Layer B mechanism interpretation, regardless of apparent trajectory closeness.

## Diagnostic events and data fields

Expect exactly 1,000 sensor events: `t=0` `INITIALIZE`, then 999 `UPDATE`s at `t=0.01…9.99 s`. No `t=10.00 s` estimator event is synthesized. For event `j∈[0,999]`, `timestamp=0.01j`, `sample_index=committed_state_step_index=10j`, and `held_input_step_index=10j−1` (`−1` at t0). Check exact scheduler timestamps and no gaps, duplicates, or reordering. The parent trajectory row at `step_index=10j−1` holds the committed state `x_{10j}` for `j>0`; t0 truth comes from the frozen initial state. Do not use the post-RK4 row at step `10j` as the same-time truth.

Each event must contain these recorded values:

| Layer | Required fields |
| --- | --- |
| Alignment | timestamp, sample index, event kind, committed state step, preceding held-input step |
| IMU | body specific-force vector and norm, body angular velocity |
| Estimator | `dt_s`, corrected body gyro, `q_pred_wb`, predicted up in body, measured normalized specific-force direction in body, correction gate and reason, body alignment error, correction fraction, `delta_q_body`, `q_after_correction_wb` |
| Offline truth join | truth `q_wb`, truth world acceleration from the already available committed `SensorContext` |
| Replay audit | all parent-shared trajectory, initialization, experiment and audit fields listed above |

At `INITIALIZE`, unexecuted prediction/correction fields remain null. Estimator snapshots never receive truth. The experiment layer joins truth by the validated timestamp and committed-state index. Logging must consume existing context and diagnostic snapshots only, without advancing sensor, dynamics, estimator, RNG, clock, controller, actuator, or RK4 stages. Log-on/log-off non-intrusion and full-horizon equivalence are separate gates.

## Formula, roll, and budget gates

For every actual gate-pass `UPDATE`, call the frozen `LayerAFormulaCheckAudit`/same checker core and report checked count, failure count, maximum absolute residual and pass/fail. Keep its `1e-10` tolerance. A nonfinite or noncomputable audit is `UNRESOLVED`; a finite formula failure is also `UNRESOLVED` for mechanism interpretation. Gate-skipped updates are logged, not fabricated as checker passes. Their correction increment must be exactly zero under the no-correction semantics; disagreement is `UNRESOLVED`.

Apply the frozen `roll_diagnostic` applicability test to every UPDATE, with its prior-roll continuity input, and check t0 truth/after quaternions by the same pure-roll bounds. For UPDATE 1, pass `(φ_truth,0, φ_after,0, φ_after,0)` as `previous_rolls`; thereafter pass the preceding UPDATE's truth/predicted/corrected rolls. Truth, predicted and corrected ZYX pitch/yaw must each satisfy `abs(angle)<1e-6 rad`; roll must satisfy `abs(roll)<π−1e-6 rad`; every quaternion must be finite with `|norm−1|≤1e-9`, free of Euler singularity, and each raw consecutive roll difference and each within-event correction jump must be `<π` in magnitude. A boundary equality fails applicability, except the explicitly inclusive unit-norm tolerance. With these strict bounds the principal roll is already a unique continuous branch; no discretionary post-hoc unwrap is allowed. If any event fails, mark the whole 999-update budget `NOT_APPLICABLE` and do not compute `S_P`, `S_C`, or `R_C`.

For each valid `UPDATE` `j=1…999`, use same-time truth and the preceding event's corrected estimate:

```text
E_j = φ_after,j − φ_truth,j
C_j = φ_after,j − φ_pred,j
P_j = (φ_pred,j − φ_after,j−1) − (φ_truth,j − φ_truth,j−1)
S_P = Σ P_j;  S_C = Σ C_j
closure = |(E_999 − E_0) − S_P − S_C|
```

Report signed `S_P`, signed `S_C`, `Σ|P_j|`, `Σ|C_j|`, and closure. Require `closure≤1e-9 rad`. Do not substitute `Σ|C_j|` for `|S_C|`.

Compute every cumulative total in chronological event order with `math.fsum` over the unrounded per-event values; apply the same rule to every correction prefix used below. Do not round Euler angles, increments, or totals before applying thresholds.

### B-1: specific-force assumption mismatch

Eligible samples are gate-pass `UPDATE`s with `|truth roll|≥0.01 rad`, valid finite specific force, and truth quaternion. Define the angle between unit vectors `u,v` as `atan2(||u×v||, u·v)` to resolve the `1e-10 rad` near-zero bound without `acos` cancellation. For each eligible sample require both `angle(measured_force_direction, e_z_body)≤1e-10 rad` and `angle(measured_force_direction, R(q_truth)^T e_z_world)≥0.01 rad`. B-1 passes iff `10 × qualifying_count ≥ 9 × eligible_count`; equality at 90% passes. Zero eligible samples or invalid direction vectors are `UNRESOLVED`.

### B-2: correction direction

Layer A's persisted `correction_direction_consistency` was populated from formula-checker pass. It validates the correction **formula**, not the sign of the roll contribution. The directional rule therefore reuses the frozen Layer A evaluator's `all(cumulative C_j < 0)` semantics, applied chronologically to Layer B's UPDATEs. Require at least one gate-pass UPDATE. Start prefix checks at the first gate-pass UPDATE and include every subsequent UPDATE, including gate-skipped events whose `C_j=0`. Every checked prefix `Σ_{i=1..j} C_i` must be strictly negative. There is **no micro-correction deadband**: exact zero at the first gate-pass fails; later zero increments preserve a previously negative prefix; positive individual increments are allowed only while every cumulative prefix remains negative. Formula consistency must separately pass for all gate-pass UPDATEs. This is a rule for persistent **cumulative** negative correction, not a claim that every increment is negative.

### B-3: main cumulative contribution

Define `R_C=|S_C|/(|S_C|+|S_P|)` only for a nonzero denominator. B-3 passes iff `E_999<−0.01 rad`, `S_C<0`, its sign agrees with the final negative roll error, `R_C>0.5` (equality fails), and closure is at most `1e-9 rad`. Zero denominator is `UNRESOLVED`. `R_C` compares two signed cumulative budget terms; it is neither a causal effect share nor a statistical explanation rate.

## Final status and persistence

| Status | Frozen decision |
| --- | --- |
| `SUPPORTED` | Parent identity/environment, full-horizon equivalence, event integrity, formula, roll applicability, B-1, B-2, budget closure and B-3 all pass. Report B-1/B-2/B-3 separately. |
| `NOT_SUPPORTED` | Identity, equivalence, data completeness, formula, roll applicability and closure are valid, but at least one computable scientific criterion B-1, B-2 or B-3 fails. |
| `UNRESOLVED` | Missing/ambiguous identity or provenance; replay mismatch; missing/nonfinite diagnostics; formula failure; roll inapplicability; no eligible B-1 sample; no gate-pass UPDATE; zero `R_C` denominator; or budget closure failure. Replay mismatch additionally blocks mechanism interpretation. |

The future independent artifact uses proposed schema identity `phase3.7.8.layer_b.v1` and records: Layer B execution commit, instrumentation commit/source fingerprint, parent experiment ID and all three raw-file SHA-256 values, this protocol's frozen Git commit/hash, parent and replay environment fingerprints, parent configuration hash, diagnostic schema `phase3.7.6a.estimator.v1`, and identities of the formula/roll/budget/direction criteria. Store the equivalence audit, each diagnostic event, B-1/B-2/B-3 judgments, failures, and final status. Do not modify any Phase 3.7.2 file. A later implementation must first give this document a fixed protocol commit identity before formal Layer B execution.

Even a `SUPPORTED` Layer B result establishes only mechanism consistency and main contribution within this synthetic plant, IdealImu, MinimalAttitudeEstimator, and fixed ATTITUDE_STEP estimator roll-error budget. It does not quantify the effect on the full vehicle trajectory or predict real-flight behavior.
