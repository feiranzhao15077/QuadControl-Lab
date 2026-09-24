# Phase 3.5.2 release candidate staging plan

_38 explicitly reviewed files are staged after the Phase 3.5.3 final document review. No commit, push, formal experiment, result artifact, or result writer is authorized here._

## Candidate scope

The [file manifest](release_candidate_file_manifest.md) supplies the per-file purpose and proposed commit decision. This review admits the 11 class-A runtime files, 11 class-B tests, six current class-C protocol/release documents, and 10 already tracked runtime modifications. It excludes pending or historical design records and every generated or machine-specific file. The explicit candidate contains **38 files**.

```mermaid
flowchart LR
    accTitle: Reviewed Release Candidate Staging Boundary
    accDescr: Runtime source, tests, and current protocol documents enter the staging candidate; design drafts and generated files remain outside it.

    manifest[Reviewed manifest] --> runtime[21 runtime files]
    manifest --> tests[11 test files]
    manifest --> docs[6 current documents]
    runtime --> index[Git staging index]
    tests --> index
    docs --> index
    drafts[7 design records] -. excluded .-> index
    outputs[Results, logs, cache, local config] -. excluded .-> index
```

### Runtime source: 21 files

Ten tracked modifications supply the sensor-context, immutable-state, pure-environment, and scheduler boundaries:

```text
core/contracts/observation.py
core/state/state.py
simulation/environment/__init__.py
simulation/environment/model.py
simulation/motors/model.py
simulation/runner/__init__.py
simulation/runner/assembly.py
simulation/runner/model.py
simulation/scheduler/__init__.py
simulation/scheduler/model.py
```

Eleven new runtime files supply the estimated arm and paired protocol:

```text
experiments/simulation/environment_fingerprint.py
experiments/simulation/estimated_attitude_loop.py
experiments/simulation/formal_estimator_preflight.py
experiments/simulation/formal_result_schema.py
experiments/simulation/formal_run_preflight.py
experiments/simulation/paired_configuration.py
experiments/simulation/paired_logging.py
experiments/simulation/paired_protocol.py
experiments/simulation/paired_run_descriptor.py
experiments/simulation/paired_runner.py
simulation/runner/sensor_context.py
```

### Required tests: 11 files

```text
tests/integration/test_estimated_attitude_short_closed_loop.py
tests/integration/test_phase3_paired_short_execution.py
tests/unit/test_estimated_attitude_loop.py
tests/unit/test_paired_configuration.py
tests/unit/test_phase3_execution_preflight.py
tests/unit/test_phase3_formal_protocol.py
tests/unit/test_phase3_paired_runner_boundary.py
tests/unit/test_phase3_protocol.py
tests/unit/test_phase3_release_candidate.py
tests/unit/test_phase3_source_manifest.py
tests/unit/test_sensor_context.py
```

### Current protocol and release documentation: 6 files

```text
docs/experiments/phase3_formal_paired_experiment_protocol.md
docs/experiments/phase3_release_candidate_final_manifest.md
docs/experiments/phase3_release_candidate_checklist.md
docs/experiments/phase3_release_candidate_staging_plan.md
docs/experiments/phase3_result_persistence_protocol.md
docs/experiments/release_candidate_file_manifest.md
```

## Per-file review result

Each proposed path is an existing `.py` or `.md` source file. The manifest identifies its origin in the Phase 1–3.5 work and its use. The 10 tracked source diffs were reviewed for the sensor, held-input, and scheduler boundary. Candidate files were checked for binary content, unusually large size, literal machine paths, embedded secret assignments, and ignored status; none matched. No candidate is itself a pending-review design document. The manifest and plan mention excluded drafts as audit evidence. These are source, test, or protocol files; none is a trajectory, metric, plot, result, log, cache, or machine-specific configuration. No controller, plant, or estimator file is edited by this staging review.

## Explicit exclusions and blockers

The following seven untracked design records are preserved outside the candidate: `D-064-revised-proposal-v2.md`, `D-068-proposal.md`, `D-069-estimated-attitude-formal-plant-boundary.md`, `phase6_6_6_consumer_validity_design.md`, `phase6_6_7_attitude_inner_loop_enable_design.md`, `phase6_estimated_formal_plant_validation_plan.md`, and `phase3_ideal_vs_estimated_paired_protocol.md`. D-068 is explicitly pending review; D-069 and the estimation plan contain historical implementation-status wording; Phase 3.1 is explicitly a historical snapshot. They require separate documentation review before a clean worktree can be claimed.

Three tracked documentation modifications also stay outside this candidate: `docs/architecture/D-067-proposal.md` remains a pending-review decision, while `docs/estimation/phase6_6_5_sensor_acceleration_contract.md` and `docs/estimation/phase6_estimation_status.md` retain earlier implementation-status wording. Their exclusion leaves the working tree dirty. Cache, `__pycache__`, bytecode, results, logs, temporary outputs, and local machine configurations are not in the whitelist.

The 21 runtime files are staged; `required_files_missing = []` **for Git's index**. The staged snapshot has 38 files, includes runner, descriptor, logging, protocol, preflight, tests, and the [final document disposition](phase3_release_candidate_final_manifest.md), and contains no results, logs, caches, or local configurations. `git diff --cached --check` reports no whitespace errors. Staging does not create a commit or make HEAD reconstruct the current source. A later reviewed commit and separate disposition of excluded documents are required before `FormalRunPreflight` can accept a clean worktree. The persistent result writer remains a separate Phase 4 blocker.
