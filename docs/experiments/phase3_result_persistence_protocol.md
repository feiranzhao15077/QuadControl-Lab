# Phase 3.4 formal paired result persistence protocol

_Format freeze only. No formal experiment or result file is produced by this document._

## Scope and identity

Each formal pair has one `experiment_id` and two explicitly labelled arms:
`IDEAL_BENCHMARK` and `ESTIMATED`. A future writer must preserve the full
[`PairRunDescriptor`](../../experiments/simulation/paired_run_descriptor.py) for
both arms and a [`PairedAudit`](../../experiments/simulation/paired_logging.py)
for every attempted arm. The pair identity includes the configuration and
component hashes, seed, dt, horizon, Git revision, clean worktree state, source
tree hash, and environment fingerprint. The writer must verify the pair
descriptor before accepting either arm. No implicit source replacement is valid.

## Required records

| Record | Required fields | Rule |
| --- | --- | --- |
| Metadata | `experiment_id`, `git_revision`, `dirty_state`, `code_tree_sha256`, `environment_fingerprint`, `configuration_hash`, plant/controller/actuator/initial-state/reference hashes | Identical fixed fields in both arms; `dirty_state=false` for a formal run |
| Experiment | `source`, `seed`, physics/control/sensor dt, `horizon` | Source is the sole arm-specific setting |
| Initialization | ESTIMATED t0 measurement source, timestamp, physics/committed/held-input indices and measurement type; IDEAL has no estimator initialization | The ESTIMATED values must match the recorded `InitialMeasurementProvenance`; never synthesize them from a later observation |
| Audit | `status`, `fallback_count`, `rejection_count`, `invalid_observation_count`, `source_transition`, `failure_step`, `failure_reason`, failure stage and source when known | `fallback_count=0`; failure reason required when status is `FAILED` |
| Trajectory | `state_index`, `timestamp`, `attitude_truth`, `angular_velocity_truth`, consumed observation source/timestamp/sample index/age/attitude/angular velocity/validity, `controller_output`, `mixer_output`, `actuator_command` | Truth is audit data and never substituted for an ESTIMATED observation; fields without an event at a physics step are explicitly null |

The on-disk format is UTF-8 JSON: one pair manifest with both descriptors and
one arm record per source. Each arm record contains metadata, experiment, audit,
and an ordered trajectory array. The writer must encode non-finite numbers as
errors, preserve exact step indices and timestamps, and reject missing required
fields. A successful arm has `status=SUCCEEDED`, null `failure_step` and
`failure_reason`, and complete trajectory records. An arm that aborts has
`status=FAILED` and a failure audit even if its trajectory is empty. Unknown
failure position is explicitly null and must not be guessed.

[`FormalFailureRecord`](../../experiments/simulation/formal_result_schema.py)
validates the minimum descriptor-plus-audit failure payload in memory. It does
not write files. A future writer must persist failure audit records before
reporting a pair as complete, including preflight failures for which no plant
step occurred. If a write fails, the pair must remain incomplete and must not
be treated as a successful experiment. File placement and atomic publication
will be reviewed with that writer in Phase 4.

## Execution gate

A formal caller must invoke `PairedRunner.preflight_formal()` before a run.
This rejects a dirty worktree, runtime source missing from the Git snapshot,
descriptor mismatch, reused controllers, and an estimator that is not fresh
`UNINITIALIZED`. The actual t0 IMU sample then initializes the estimator. Before
the first controller call, the estimated arm requires `READY`, a recorded t0 IMU
measurement with timestamp 0, and a matching ESTIMATED observation. A failure
aborts the arm; there is no IDEAL fallback. The ordinary in-memory paired
runner remains a development path and does not itself persist formal results.

## Minimal writer interface for Phase 4 review

A formal result writer is required before any run is presented as a durable
formal experiment. This is an interface design, not an implementation:

| Operation | Input | Required effect |
| --- | --- | --- |
| `begin_pair` | Both validated descriptors | Open one pair identity; reject mismatched fixed fields |
| `record_preflight_failure` | Pair identity, failed gate, reason | Persist a pair-level failure audit even when no arm starts |
| `record_arm_success` | Source, complete `PairedLog`, optional ESTIMATED initialization provenance | Validate schema and source, then persist one successful arm |
| `record_arm_failure` | Source, `FormalFailureRecord`, available partial records | Persist failure audit even if trajectory is empty; never substitute IDEAL data |
| `finalize_pair` | Pair identity and both arm outcomes | Publish success only when both arms and audits are complete; otherwise publish failure |

The writer must validate `fallback_count == 0`, preserve exact descriptor and
environment identities, and use atomic publication so a partial write cannot
appear as a successful pair. The existing `PairedRunner.run()` returns in-memory
records and does not invoke this interface. Implementing and reviewing the
writer, including failure behavior, remains an execution blocker.
