# Phase 3.7.10 final result freeze and evidence map

_QuadControl-Lab formal paired and mechanism evidence, frozen before visualization._

---

## 📋 Scope and evidence chain

Formal closed-loop phenomenon → exploratory diagnosis → Layer A controlled mechanism → Layer B full-loop mechanism → final evidence boundary.

Phase 3.7.2/3.7.3 quantities below are the predeclared paired metrics. Phase 3.7.4 diagnostic quantities remain **exploratory** and are not promoted into those metrics. Layer A and B judgments use their separately frozen mechanism criteria. This document performs no new experiment or post-hoc criterion selection.

The Phase 3.7.3 numeric report was not found as a separately committed file. Its supplied rounded values were independently checked, read-only, against the Phase 3.7.2 artifacts using the frozen [metric definitions](phase3_7_1_metric_definitions.md). This document is the versioned map of those values and their source hashes.

## 🗂️ Artifact identities and hashes

All SHA-256 values below identify raw published files. The read-only audit used the existing Layer A/B disk validators and verified the parent file hashes. Logical keys in the provenance tables refer to these full hashes.

| Key | Experiment and file | Raw SHA-256 |
| --- | --- | --- |
| P-M | `phase3-paired-attitude_step-f10822c4aecb/manifest.json` | `98c1dd2d861adccd6633a7fc2a8644614e29e517e6e79e390fadc47db8b5e8a7` |
| P-I | `phase3-paired-attitude_step-f10822c4aecb/IDEAL_BENCHMARK.json` | `ace54199fc8b9e65c45bc8f037def161e2092dc25d988446e6b58cd3cb0dfd53` |
| P-E | `phase3-paired-attitude_step-f10822c4aecb/ESTIMATED_ATTITUDE_LOOP.json` | `4a2fe35e45112cd7a59acf681dd794cc0abd47c4de8baac085201f6cd8e88951` |
| A-M | `phase3-layer-a-6de46f1badbadf8e/manifest.json` | `cb99d22ee9e30e88df6509987a660afd015fc2045b11e923e2af2b2d2328dbb0` |
| A-1 | `phase3-layer-a-6de46f1badbadf8e/LAYER_A1_GRAVITY_CONSISTENT.json` | `5e346ea9772fe874223726939d44db4eaf088f3173226d6d5b4d9abe0de9bbf1` |
| A-2 | `phase3-layer-a-6de46f1badbadf8e/LAYER_A2_BODY_Z_DIRECTION.json` | `c8281a4a052cc18d37221bc561ee810dafb2f60b52353da0f3f638ba7f14e237` |
| A-X | `phase3-layer-a-6de46f1badbadf8e/analysis.json` | `e645f42e2bc3e3a8543083de1aefe6f03c8c25112b101186831c7ed59288a795` |
| B-M | `phase3-layer-b-6f94328e3370c73d/manifest.json` | `2255801d96128f30938303bb6551ea74d39849a05fec7e0c84f3e6a9bf25a97e` |
| B-R | `phase3-layer-b-6f94328e3370c73d/replay.json` | `0eaf664db7ea3b61f324c433d717cd3606f4846206a8d41f19f4276166b30d9e` |
| B-D | `phase3-layer-b-6f94328e3370c73d/diagnostics.json` | `8cedbf8f76336ad7c56278a2f0e2863452e12c2a6a9c9e531eaca88128a2ce51` |
| B-X | `phase3-layer-b-6f94328e3370c73d/analysis.json` | `779a962f36500323c115fd7650d89fa90d9ac1377d1557e1f6956530c6e3f700` |

Local artifact roots at freeze: `E:\deepseekworks\QuadControl-Lab-v2-phase3-7-2-artifacts-cf13a88`, `E:\deepseekworks\QuadControl-Lab-v2-layer-a-results-7652b18`, and `E:\deepseekworks\QuadControl-Lab-v2-layer-b-results-e065ac7`. The P-M/P-I/P-E pair has protocol commit `cf13a880b1a94fefc6483f9084baf0cda9e85301`. Layer A has schema `phase3.7.7.layer_a.v1`, experiment ID `phase3-layer-a-6de46f1badbadf8e`, created-by commit `7652b18b636c6c97d18bca61cfa260a8544f640f`, and final status `SUPPORTED` at `A-X:criterion_evaluation.final_status`. Layer B has schema `phase3.7.9.layer_b.v1`, execution commit `e065ac7f36063d76610be8a4f793ba17b3ec69d4`, protocol commit `746e297dec4a9644b16af5a8cd88a977d54b9ff9`, and final status `SUPPORTED` at `B-M:final_status`.

### Diagnostic `dt_s` erratum provenance

The Layer B manifest does **not** have a native erratum field. Its `execution_commit` points to the committed `phase3_7_8_layer_b_protocol_erratum_dt_semantics.md`, whose identity is `phase3.7.9b2.layer_b_dt_semantics.erratum.v1` and committed raw-content SHA-256 is `05271916ce9112276bf7353a7d3e555f1ae662328c36bfce640654d262ce6151`. This is reconstructed **execution provenance**, not a manifest field. The original Layer B protocol commit remains `746e297dec4a9644b16af5a8cd88a977d54b9ff9`; the erratum changes only diagnostic interval validation, not parent equality or scientific thresholds.

## 📏 Formal paired phenomenon: Phase 3.7.3

All seven displayed values are **derived** from P-I and P-E (both source hashes in the catalog); none is a direct stored metric field. Pair truth rows by `state_index` and exact `timestamp`, using `k=1…10000`. For unit quaternions use `d_q=2 acos(clamp(|q_I·q_E|,0,1))`; for body rates use `d_ω=||ω_I−ω_E||₂`. The exact alignment, normalization, exclusion of `x_0`, and observation-sample rule are frozen in the metric definitions.

| Displayed field | Frozen value | JSON paths in P-I and P-E | Reconstruction |
| --- | ---: | --- | --- |
| RMS true-attitude paired angular distance | `1.096029 rad` | `trajectory[*].state_index`, `.timestamp`, `.attitude_truth` | `sqrt(mean(d_q²))` |
| RMS true-body-rate paired difference | `0.201693 rad/s` | `trajectory[*].state_index`, `.timestamp`, `.angular_velocity_truth` | `sqrt(mean(d_ω²))` |
| Maximum true-attitude paired angular distance | `1.969332 rad` | Paired `trajectory[*].attitude_truth` | `max(d_q)` |
| Maximum true-body-rate paired difference | `0.212150 rad/s` | Paired `trajectory[*].angular_velocity_truth` | `max(d_ω)` |
| RMS controller torque-command paired difference | `0.000441743 N·m` | Paired control rows: `trajectory[*].step_index`, `.controller_output.wrench.torque_body_Nm` | `sqrt(mean(||τ_I−τ_E||₂²))` over matching control steps |
| IDEAL same-side observation-to-truth attitude RMS | `0 rad` | P-I `trajectory[*].sample_index`, `.attitude`, same-side truth `state_index`, `.attitude_truth` | `sqrt(mean(d_q(observation, truth at sample_index)²))`, excluding sample 0 |
| ESTIMATED same-side observation-to-truth attitude RMS | `1.184857 rad` | P-E fields as above | Same rule, 999 eligible consumed observations |

The read-only recomputation produced unrounded values `1.0960292852879217`, `0.20169250516347728`, `1.9693324882058136`, `0.21214969578888504`, `0.00044174327003064794`, `0`, and `1.1848572548942073` respectively. Their displayed values match the supplied Phase 3.7.3 report at its stated precision. These are trajectory-separation and observation-error metrics, not tracking, stability, estimator-generalization, or flight-performance claims.

## 🧪 Controlled mechanism: Layer A

Every value below is **direct** at `A-X:case_results.<case>.frozen_outputs.<field>`; the source SHA-256 for each row is A-X in the catalog. `A-1` and `A-2` retain the corresponding per-event inputs and are allowed for the planned controlled-case figure.

| Field | A1 gravity-consistent | A2 body-z direction | JSON field under each case |
| --- | ---: | ---: | --- |
| Terminal attitude error | `0 rad` | `0.3354319429327265 rad` | `terminal_attitude_error_rad` |
| Terminal roll error | `-2.1506799952053512e-8 rad` | `-0.3354319429327282 rad` | `terminal_roll_error_rad` |
| Signed cumulative correction | `+1.1182645722265794e-7 rad` | `-0.3354318095994733 rad` | `signed_cumulative_correction_roll_rad` |

Both cases have `checked_update_count=200`, `failure_count=0`, and `pass=true` at `A-X:case_results.<case>.formula_checker`; `A-X:criterion_evaluation.final_status` is `SUPPORTED`. These fields are direct, not recalculated from event records here. Layer A compares controlled estimator inputs, not full-plant vehicle trajectories.

## 🔬 Full-loop mechanism: Layer B

Unless marked otherwise, each row is **direct** from B-X and its full SHA-256 in the catalog. B-M stores final status and identities; B-D stores event records; B-R stores the parent-shared replay projection.

| Field | Frozen value | JSON path | Status |
| --- | ---: | --- | --- |
| Parent rows checked | `10000` | `B-X:replay_equivalence.checked_row_count` | Direct |
| Recursive fields checked | `328049` | `B-X:replay_equivalence.checked_field_count` | Direct |
| Parent mismatches | `0` | `B-X:replay_equivalence.mismatch_count` | Direct |
| Formula UPDATEs checked / failures / max residual | `999 / 0 / 0.0` | `B-X:formula_audit.checked_update_count`, `.failure_count`, `.max_abs_residual` | Direct; `status=PASS` |
| B-1 eligible / simultaneous passes / fraction | `993 / 993 / 1.0` | `B-X:B1_result.eligible_count`, `.simultaneous_pass_count`, `.pass_fraction` | Direct; `status=PASS` |
| B-2 eligible / evaluated / prefix violations | `999 / 999 / 0` | `B-X:B2_result.eligible_count`, `.evaluated_count`, `.prefix_violation_count` | Direct; `status=PASS` |
| B-2 cumulative signed correction | `-2.074123335176487 rad` | `B-X:B2_result.cumulative_signed_correction` | Direct |
| `E₀` | `0.0 rad` | `B-D:[0].truth_q_wb`, `[0].q_after_correction_wb` | **Derived / reconstructible** |
| `Eₙ` | `-2.0730643163674087 rad` | `B-X:B3_result.terminal_roll_error` | Direct |
| `Eₙ−E₀` | `-2.0730643163674087 rad` | Prior two rows | **Derived / reconstructible** |
| `S_P` / `S_C` | `0.0010590188090782893 / -2.074123335176487 rad` | `B-X:B3_result.S_P`, `.S_C` | Direct |
| `sum_abs_P` / `sum_abs_C` | `0.0019289552619062883 / 2.074123335176487 rad` | `B-X:B3_result.sum_abs_P`, `.sum_abs_C` | Direct |
| Budget closure residual | `0.0 rad` | `B-X:B3_result.closure_residual` | Direct |
| `R_C` | `0.9994896743377543` | `B-X:B3_result.R_C` | Direct; `B3_result.status=PASS` |
| Layer B final status | `SUPPORTED` | `B-M:final_status` | Direct |

Event total `1000`, `INITIALIZE=1`, and `UPDATE=999` are **derived / reconstructible** as `len(B-D)` and counts of `B-D[*].event_kind`; `B-X:event_integrity=true` directly records the validation result. The roll applicability flag is direct at `B-X:B3_result.roll_applicable=true`. Its checked-event count `999` is **derived / reconstructible** from the 999 UPDATE events and the frozen evaluator, which traverses every UPDATE before returning applicable; there is no separately named count or reason field in B-M/B-X. With `roll_applicable=true`, the inapplicability reason is not applicable.

For `E₀`, apply the frozen pure-roll ZYX extraction to both t0 quaternions in B-D, then subtract `roll(q_after,0)−roll(q_truth,0)`. The stored t0 pair gives `0.0 rad`. Subtract this from the direct terminal roll error for `Eₙ−E₀`. No new metric, tolerance, or causal attribution is introduced. `R_C=|S_C|/(|S_C|+|S_P|)` compares the two **signed net cumulative** budget terms; it is not an effect share for the vehicle trajectory.

## 🧭 Frozen conclusion and boundary

Permitted final wording, restricted to the synthetic plant, IdealImu, MinimalAttitudeEstimator, fixed `ATTITUDE_STEP`, seed 0, noiseless and disturbance-free 10 s protocol:

1. Replacing the IDEAL observation source with ESTIMATED under the paired plant/controller conditions produces a measured difference in true attitude and body-rate trajectories.
2. Layer A controlled inputs support that changing specific-force **direction**, while holding gyro, specific-force norm, initialization, and timestamps fixed, can produce the predeclared correction and roll-error evolution.
3. Layer B full-loop diagnostics support direct mechanism consistency between the specific-force gravity-direction assumption mismatch and the observed estimator roll divergence.
4. Correction is the larger term in the predeclared estimator roll-error **net cumulative** two-term budget.

Prohibited wording includes: interpreting `R_C≈99.95%` as a causal explanation rate for IDEAL/ESTIMATED vehicle trajectory separation; claiming correction caused all closed-loop differences or disabling it would restore the IDEAL trajectory; asserting stability, general estimator accuracy, real-flight ability, hardware validity, all-IMU-estimator behavior, or behavior under realistic noise/bias. The single seed and synthetic setting do not establish those claims.

The project's research positioning is: **“Auditable quadrotor simulation platform for studying observation-source and estimator-assumption effects on closed-loop attitude behavior.”** 中文：**“面向观测来源与估计假设影响分析的可审计四旋翼闭环仿真平台”。** It is not presented as a new quadrotor controller algorithm or a completed real flight-control system.

## 🎨 Visualization allowlist and frozen figure plan

Formal numeric figures may read only P-M/P-I/P-E, A-M/A-1/A-2/A-X, B-M/B-R/B-D/B-X, and the reconstruction rules explicitly listed above. Figure 1 is a conceptual architecture schematic sourced from the frozen paired and Layer B protocols, with no empirical numeric series. No exploratory scratch analysis, new simulation, unregistered threshold, extra seed, or newly selected quantitative claim may enter a formal figure. A pointwise trace may visualize a *predeclared per-step definition* from the parent artifact without reporting a new onset time or threshold.

| Figure | Source and allowed fields | Scientific message | Caption boundary |
| --- | --- | --- | --- |
| 1. System and paired observation architecture | Frozen Phase 3.7.1 paired protocol, Phase 3.7.8 Layer B protocol; source labels only | One plant/controller chain, two explicit observation sources | Schematic, not measured performance or complete flight stack |
| 2. Formal IDEAL vs ESTIMATED response | P-I/P-E `trajectory[*].timestamp`, `.attitude_truth`, `.angular_velocity_truth`, and predeclared paired distances | Same-condition true trajectories differ after source substitution | One deterministic seed; no stability or superiority claim |
| 3. Observation → control → state divergence timeline | P-I/P-E consumed `.observation_timestamp`, `.sample_index`, `.attitude`, `.controller_output.wrench.torque_body_Nm`, same-arm truth and paired truth; frozen pointwise `d_q`, `d_ω`, `d_τ` definitions | Show recorded ordering of observation, command, and state separation | Descriptive timeline only; no post-hoc onset threshold or causal lag estimate |
| 4. Layer A controlled mechanism | A-1/A-2 `event_records`; A-X `case_results.*.frozen_outputs` and formula audit | Controlled direction substitution changes correction and roll error | Estimator-level synthetic inputs, not full-loop counterfactual |
| 5. Layer B estimator roll-error budget | B-X B-1/B-2/B-3, formula audit, B-D t0 quaternions for `E₀` | Show frozen B-1/B-2/B-3 status and signed net `S_P`/`S_C` budget with closure | `R_C` is only a two-term net-budget ratio; no vehicle-divergence causal percentage |

Figures are planned here, not produced. A later caption must cite the exact artifact key and full SHA-256 in this document and label direct versus reconstructed quantities.
