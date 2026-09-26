# Phase 3.7.1 pre-run checklist

Status: review checklist for the first formal `ATTITUDE_STEP` pair. Completing this document does not run an experiment. Apply it immediately before a later Phase 3.7.2 run.

## Protocol release

- [ ] The [experiment protocol](phase3_7_1_formal_paired_protocol.md) and [metric definitions](phase3_7_1_metric_definitions.md) are present in the designated, reviewed protocol-snapshot commit.
- [ ] The execution checkout is clean at that protocol-snapshot commit, a docs-only descendant of runtime-code baseline `043f97d7e3314874b2ba0bc7b234c1be3f57a93b`. The exact execution HEAD must be recorded in both descriptors and the artifact; do not substitute the older baseline HEAD.
- [ ] Scenario is exactly `ATTITUDE_STEP`; seed list is `[0]`; physics/control/sensor dt are `0.001/0.01/0.01 s`; horizon is `10.0 s`. No parameter, reference, noise, bias, disturbance, or actuator change is permitted after review.
- [ ] Expected `configuration_hash` is `f10822c4aecb63b6f82951f36aa875f9f71d7d6bdd9075be561bac31922c9eca`; expected `code_tree_sha256` is `de9fc41406cf259c6d4711159343c890ded41668c66f87f679c8e44cc2fbbec0`.

## Clean source and preflight

- [ ] `git status --porcelain` is empty in the execution checkout; all runtime Python source is tracked by Git; no result, cache, or local configuration is staged.
- [ ] Descriptor environment fingerprint matches Python `3.11.9`, platform `Windows-10-10.0.26200-SP0`, NumPy `2.4.6`, PyYAML `6.0.3`, SciPy `1.17.1` (fingerprint SHA-256 `0516ce2dc933ab35924288ea47ec47b662d9c2f6459932ac62656a1aae0f6c41`). Any mismatch stops the run for review.
- [ ] Both descriptors share every fixed field and differ only in `observation_source`; the IDEAL and ESTIMATED arms are fresh, with the ESTIMATED estimator `UNINITIALIZED` before t0.
- [ ] Formal execution uses `PairedRunner.run_formal()` and its mandatory formal preflight. Ordinary `run()` is not a formal execution entry. The t0 sensor sample and first-control initialization checks remain armed.
- [ ] Output location is outside the Git checkout, writable, and has no existing destination for this `experiment_id`. Do not overwrite the Phase 3.7.0 HOVER smoke artifact.

## Artifact admission after the later run

- [ ] Exactly `manifest.json`, `IDEAL_BENCHMARK.json`, and `ESTIMATED_ATTITUDE_LOOP.json` are published atomically under one experiment ID.
- [ ] Both arm records have the intended commit, configuration hash, environment fingerprint, seed, source mode, and expected physics-step structure; source transitions and fallback counts remain zero.
- [ ] On any preflight, observation, execution, or logging failure, retain the writer's failure audit. Do not silently retry, switch to IDEAL, fill missing records, or calculate successful-pair metrics.
- [ ] Only after all checks pass, apply the predeclared artifact-only metrics. Keep interpretation limited to this deterministic simulated pair.
