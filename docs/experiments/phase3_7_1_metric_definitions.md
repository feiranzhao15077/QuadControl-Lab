# Phase 3.7.1 metric definitions

Status: definitions frozen before the first `ATTITUDE_STEP` formal pair. All inputs below must come from that pair's `FormalResultWriter` JSON artifact. This document defines calculations; it contains no calculated value.

## Artifact admission gate

Read `manifest.json`, `IDEAL_BENCHMARK.json`, and `ESTIMATED_ATTITUDE_LOOP.json`. Admit a pair to numeric metrics only if:

1. Manifest and both arm audits say `SUCCEEDED`; both `fallback_count` values and manifest fallback are zero; rejection and invalid counts are zero; all `source_transition` entries are false.
2. Both descriptors match in every field except `observation_source`; commit, configuration and environment identities match the [protocol](phase3_7_1_formal_paired_protocol.md). Both arm metadata objects match their descriptors.
3. Each trajectory has 10,000 consecutive `step_index` values `0…9999`, consecutive `state_index` values `1…10000`, and finite truth vectors at the frozen physics grid. Each consumed observation has the arm's expected source, valid controller input, finite timestamp, nonfuture `sample_index`, and a matching control record.
4. No required field is missing. `null` observation/control fields are allowed only on physics steps with no control event. No interpolation, zero fill, or replacement with truth is allowed.

If an arm fails, report only the audit fields defined under **Failure metrics**. A pair with incomplete or invalid schema has no numeric primary or secondary metric.

## Alignment and notation

For arm `a ∈ {I,E}`, let `q_a(k)` and `ω_a(k)` be `attitude_truth` and `angular_velocity_truth` in the row with `state_index = k`, `k = 1…N`, `N = 10000`. Pair rows by `state_index` and exact `timestamp`; never pair by array position alone. Quaternions are `[w,x,y,z]`; normalize each finite nonzero quaternion for angular distance and reject a zero norm. Define

`d_q(k) = 2 acos(clamp(abs(dot(q_I(k), q_E(k))), 0, 1))` in radians, and
`d_ω(k) = ||ω_I(k) − ω_E(k)||₂` in rad/s.

Absolute quaternion dot product makes `q` and `−q` the same orientation. No Euler-angle subtraction is used. The trajectory starts with committed state `x_1`; the initial `x_0` is not a truth row in the writer artifact and is excluded from these metrics.

## Primary metrics

| Metric | Exact definition | Artifact fields |
| --- | --- | --- |
| RMS true-attitude pair separation | `sqrt(sum(k=1…N, d_q(k)^2) / N)`; radians | Both arms' `trajectory[*].state_index`, `timestamp`, `attitude_truth` |
| RMS true-body-rate pair separation | `sqrt(sum(k=1…N, d_ω(k)^2) / N)`; rad/s | Both arms' `trajectory[*].state_index`, `timestamp`, `angular_velocity_truth` |

These quantify trajectory separation after observation-source replacement. They are not tracking-error, stability, or superiority measures.

## Secondary metrics

| Metric | Exact definition | Artifact fields |
| --- | --- | --- |
| Maximum true-attitude separation | `max(k=1…N, d_q(k))`; radians | Paired truth attitudes |
| Maximum true-body-rate separation | `max(k=1…N, d_ω(k))`; rad/s | Paired truth body rates |
| RMS commanded-torque separation | At control `step_index` present in both arms, let `d_τ(j)=||τ_I(j)−τ_E(j)||₂`, where `τ` is `controller_output.wrench.torque_body_Nm`; report `sqrt(mean(d_τ(j)^2))` in N·m. Reject mismatched control-step sets. | Both arms' `trajectory[*].step_index`, `controller_output.wrench.torque_body_Nm` |
| Per-arm RMS observation attitude error | For each consumed observation with `sample_index = s ≥ 1`, pair `attitude` with that **same arm's** truth row whose `state_index = s`; apply the quaternion distance above and report its RMS in radians. Exclude `s=0`, because the artifact has no `x_0` truth row. | `sample_index`, `attitude`, same-arm `state_index`, `attitude_truth` |
| Per-arm maximum observation age | Maximum finite `observation_age` over consumed observations; seconds. | `trajectory[*].observation_age` |

Do not infer reference tracking error from `reference_hash`: the writer records reference identity, not a numeric reference time series. Do not compute settling time, overshoot, robustness, uncertainty intervals, p values, or a performance score in this first pair.

## Failure metrics

For every attempted pair, report `status`, `fallback_count`, `rejection_count`, `invalid_observation_count`, and `source_transition` from the manifest and arm audits. For a failure, additionally report `failed_side`, `failure_phase`, `failure_step`, `failure_timestamp`, and `failure_reason` exactly as stored; preserve `null` for unknown positions. Any nonzero fallback or source transition is a protocol failure. With one seed, do not report a failure *rate* or estimate a failure probability.
