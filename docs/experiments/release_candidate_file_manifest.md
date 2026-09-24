# Phase 3.5.1 release candidate file manifest

_The Phase 3.5.1 audit covered 31 untracked files before this document and its unit test were added. Phase 3.5.2 revises the staging decisions below; staging is reported in the separate plan._

## Classification and commit decision

`A` is required runtime source, `B` is test source, `C` is current frozen protocol or release documentation, and `D` is historical, pending-review, or future design material. “Yes” means proposed for a reviewed formal release commit. “Separate” means preserve or reconcile in a separately reviewed documentation commit before attempting a clean formal run; leaving the file untracked keeps the worktree dirty.

| File path | Class | Purpose | Formal release commit? | Reason |
| --- | --- | --- | --- | --- |
| `experiments/simulation/environment_fingerprint.py` | A | Python, platform, and dependency identity | Yes | Descriptor provenance depends on it |
| `experiments/simulation/estimated_attitude_loop.py` | A | ESTIMATED observation and plant assembly | Yes | Required estimated arm |
| `experiments/simulation/formal_estimator_preflight.py` | A | t0 IMU and first-control initialization gate | Yes | Required no-truth initialization audit |
| `experiments/simulation/formal_result_schema.py` | A | Validated formal failure record | Yes | Required failure audit contract |
| `experiments/simulation/formal_run_preflight.py` | A | Clean-source and descriptor gate | Yes | Required formal entry preflight |
| `experiments/simulation/paired_configuration.py` | A | Shared paired configuration and arm construction | Yes | Fixes common plant and controller inputs |
| `experiments/simulation/paired_logging.py` | A | Symmetric in-memory logs and audit | Yes | Required paired record schema |
| `experiments/simulation/paired_protocol.py` | A | Paired observation and log protocol | Yes | Required source and schema rules |
| `experiments/simulation/paired_run_descriptor.py` | A | Fixed-input hashes and source-tree identity | Yes | Required reconstructible run descriptor |
| `experiments/simulation/paired_runner.py` | A | Paired execution and formal preflight entry | Yes | Required paired runner boundary |
| `simulation/runner/sensor_context.py` | A | Committed-state sensor context and acceleration | Yes | Required ESTIMATED measurement input |
| `tests/integration/test_estimated_attitude_short_closed_loop.py` | B | Short estimated feedback integration guard | Yes | Preserves earlier information-flow evidence |
| `tests/integration/test_phase3_paired_short_execution.py` | B | Short paired assembly guard | Yes | Guards the shared runner without a formal study |
| `tests/unit/test_estimated_attitude_loop.py` | B | Estimated source and freshness guards | Yes | Covers required runtime boundary |
| `tests/unit/test_paired_configuration.py` | B | Shared configuration parity | Yes | Guards the single fixed-input source |
| `tests/unit/test_phase3_execution_preflight.py` | B | Formal source and estimator preflight | Yes | Guards reject-on-failure behavior |
| `tests/unit/test_phase3_formal_protocol.py` | B | Formal protocol consistency | Yes | Guards source as sole variable |
| `tests/unit/test_phase3_paired_runner_boundary.py` | B | Descriptor, logging, and runner boundary | Yes | Guards paired execution inputs |
| `tests/unit/test_phase3_protocol.py` | B | Earlier paired protocol contract | Yes | Preserves protocol regression coverage |
| `tests/unit/test_phase3_release_candidate.py` | B | Release gate and environment audit | Yes | Guards RC checks |
| `tests/unit/test_sensor_context.py` | B | Sensor context ownership and provenance | Yes | Guards initial measurement boundary |
| `docs/architecture/D-068-proposal.md` | D | Consumer-specific validity proposal | Separate | Explicitly marked Draft Pending Review |
| `docs/architecture/D-069-estimated-attitude-formal-plant-boundary.md` | D | Earlier Phase 1 formal-plant freeze | Separate | Frozen for Phase 1 but implementation-status text is now stale |
| `docs/estimation/phase6_estimated_formal_plant_validation_plan.md` | D | Future formal-plant validation plan | Separate | Planning record, not the current paired protocol |
| `docs/experiments/phase3_formal_paired_experiment_protocol.md` | C | Formal paired experiment protocol | Yes | Defines the fixed/variable split |
| `docs/experiments/phase3_ideal_vs_estimated_paired_protocol.md` | D | Paired protocol precursor | Separate | Explicitly labelled a historical Phase 3.1 snapshot |
| `docs/experiments/phase3_release_candidate_checklist.md` | C | RC gate status | Yes | Records unresolved release blockers |
| `docs/experiments/phase3_result_persistence_protocol.md` | C | Success and failure persistence format | Yes | Required before writer review |
| `docs/architecture/D-064-revised-proposal-v2.md` | D | Earlier observation-boundary draft | Separate | Pending human review; preserve outside the formal RC commit |
| `docs/estimation/phase6_6_6_consumer_validity_design.md` | D | Historical validity design snapshot | Separate | Historical wording is not current runtime status |
| `docs/estimation/phase6_6_7_attitude_inner_loop_enable_design.md` | D | Historical inner-loop design snapshot | Separate | Historical wording is not current runtime status |

Subsequent audits added four files that were not in the initial 31:

| File path | Class | Purpose | Formal release commit? | Reason |
| --- | --- | --- | --- | --- |
| `docs/experiments/release_candidate_file_manifest.md` | C | This source-closure inventory | Yes | Makes the reviewed file set explicit |
| `tests/unit/test_phase3_source_manifest.py` | B | Manifest and ignored-source checks | Yes | Guards the inventory boundary |
| `docs/experiments/phase3_release_candidate_staging_plan.md` | C | Explicit staging whitelist and exclusions | Yes | Records the reviewed candidate index |
| `docs/experiments/phase3_release_candidate_final_manifest.md` | C | Final disposition of ten remaining documents | Yes | Records the last RC staging decision |

## Runtime import closure

Static Python import traversal from all 11 class-A files reached **63 local modules**. Every referenced local module exists; `missing_local_modules = []`. Before staging, the closure contained the 11 untracked runtime files listed in class A. Other local dependencies resolve to tracked paths, though several tracked runtime paths have uncommitted modifications. External dependencies are standard-library modules, NumPy, and PyYAML; the environment fingerprint also records SciPy when installed.

`required_files_missing` is the set of on-disk runtime Python files absent from Git's tracked index. It contained the 11 class-A files above before staging. After the explicit Phase 3.5.2 `git add`, the **index** reports `required_files_missing = []`. HEAD still points to the earlier commit and cannot reconstruct these additions until a reviewed commit is made. No commit or push is performed here.

## Exclusions and hygiene

No cache, `__pycache__`, `.pyc`, results, logs, temporary output, or machine-specific local configuration is proposed for the formal release commit. The ignored-file audit found cache and bytecode artifacts only, with **zero ignored Python runtime sources** and **zero ignored non-cache files**. No untracked configuration file contains local machine paths. Class-D design documents remain preserved and require an explicit separate disposition before the worktree can be clean.
