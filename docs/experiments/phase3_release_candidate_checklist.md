# Phase 3.5 formal experiment release candidate checklist

_Audit snapshot: 2026-09-24. No formal experiment or result artifact was produced._

## Decision

**Release candidate source staging: COMPLETE; formal execution: BLOCKED.** The
protocol and execution preflight exist, and 38 reviewed files are staged. HEAD
cannot yet reconstruct the staged source, excluded documents keep the worktree
dirty, and there is no reviewed persistent result writer. No commit, stash, or
push is performed by this audit.

```mermaid
flowchart LR
    accTitle: Formal Paired Experiment Release Gate
    accDescr: Protocol and preflight are available; a clean reconstructible commit and reviewed writer are required before formal execution.

    protocol[Protocol frozen] --> preflight[Formal preflight]
    preflight --> source[Clean reconstructible Git snapshot]
    source --> writer[Reviewed result writer]
    writer --> run[Formal paired execution]
```

| Gate | Current state | Evidence / required action |
| --- | --- | --- |
| Protocol ready | YES | [Formal paired protocol](phase3_formal_paired_experiment_protocol.md) and [persistence protocol](phase3_result_persistence_protocol.md) specify fixed inputs, source isolation, audit, and failure format |
| Source manifest generated | YES | [File manifest](release_candidate_file_manifest.md) classifies the 31 pre-existing untracked files and four later audit files |
| Final document disposition | YES | [Final manifest](phase3_release_candidate_final_manifest.md) retains ten draft, historical, or stale-status documents outside this RC |
| Dependency closure checked | YES for local existence | Static traversal from 11 runtime sources reached 63 local modules; no local module is absent; those 11 files were untracked before staging |
| Staging candidate created | YES | [Staging plan](phase3_release_candidate_staging_plan.md) lists 38 explicit paths; `git add` was limited to those paths |
| Staged files reviewed | YES | `git diff --cached --check` passed; staged paths include runner, descriptor, logging, protocol, preflight, and tests, with no generated or local files |
| No untracked runtime source | YES in Git index | `required_files_missing = []` after staging; HEAD still lacks the additions until commit |
| Execution preflight ready | YES as a callable gate | `PairedRunner.preflight_formal()` invokes `FormalRunPreflight`; it rejects dirty or untracked runtime source and arms the t0 estimator checks |
| Clean commit required | BLOCKED | Runtime changes are staged but uncommitted; excluded design documents and tracked documentation changes remain in the worktree |
| Environment captured | Interface ready | `EnvironmentFingerprint` records Python, platform, NumPy, PyYAML, and optional SciPy version; a formal descriptor must capture and recheck it at execution |
| No fallback | Enforced by current contracts | ESTIMATED errors abort; pair audit requires `fallback_count=0` |
| No truth injection | Enforced at initialization boundary | t0 initialization accepts `ImuMeasurement`, records committed context provenance, and checks `READY` before first control; no `QuadState` injection is accepted there |
| Persistent results | BLOCKED | [Minimal writer interface](phase3_result_persistence_protocol.md#minimal-writer-interface-for-phase-4-review) is designed only; success and failure audit publication needs implementation and review |

## Git snapshot audit

Before staging, `required_files_missing` contained the following runtime Python
files absent from Git's tracked index:

```text
required_files_missing = [
  experiments/simulation/environment_fingerprint.py,
  experiments/simulation/estimated_attitude_loop.py,
  experiments/simulation/formal_estimator_preflight.py,
  experiments/simulation/formal_result_schema.py,
  experiments/simulation/formal_run_preflight.py,
  experiments/simulation/paired_configuration.py,
  experiments/simulation/paired_logging.py,
  experiments/simulation/paired_protocol.py,
  experiments/simulation/paired_run_descriptor.py,
  experiments/simulation/paired_runner.py,
  simulation/runner/sensor_context.py,
]
```

After the explicit Phase 3.5.2 staging step, **the index reports
`required_files_missing = []`**. This does not make HEAD or the worktree clean.

Tracked modifications in `core/contracts`, `core/state`, `simulation/environment`,
`simulation/motors`, `simulation/runner`, and `simulation/scheduler` also prevent
HEAD from reproducing the current runtime. Required protocol documents and
tests are staged; pending or historical design records remain outside this
candidate. Ignored files are cache and bytecode artifacts; no ignored `.py`
runtime source was found.

## Dependency and writer boundary

The experiment composition layer contains the paired configuration, runner,
descriptor, logging schema, environment fingerprint, and estimator preflight.
`PairedRunner.preflight_formal()` reaches the source and descriptor gate; the
ESTIMATED arm then validates t0 IMU provenance and estimator readiness before
the first control event. The ordinary `run()` remains an in-memory development
path. A future formal entry must require formal preflight and the persistent
writer; invoking `run()` alone does not establish a formal release record.

The writer interface is limited to pair creation, preflight failure audit,
arm success/failure records, and atomic finalization. Its implementation must
be reviewed separately; this checklist adds no execution or persistence code.
