# Phase 7 independent acceptance

_V1 batch interrupted, 2026-10-21. G7 did not pass; original records retained._

The campaign contains 80 distinct new full takeoff/navigation/landing tasks,
20 in each truth/estimated by known/observed-map group, plus four separate
preselected bit-identical repeat diagnostics. All primary failures remain in
their declared denominators. The complete protocol is in phase7_protocol.md.

Catalog SHA-256:
`759418b5881be41cf2e2de62aa6ad15f4bfa88509dc91693f59ab909921d5ca0`.

44 focused tests, C# managed checks and the historical 2 s bit-identical
numerical prefix pass. Actual Unity recording/encoding was tested against a
historical development source; it is excluded from the 80-task acceptance.

Live source/flight/result records are retained in
`results/autonomy/phase7/campaign-3f9440206e054104a3dad4e36669ae2e/manifest.json`.
No numerical, controller, sensor, planner, geometry or gate changes are allowed
while the batch runs. A failed task is not replaced by another map or a repeat.

Two representative identities were fixed before execution:
`p7_known_estimated_01` and `p7_observed_estimated_01`. Actual Unity pose/time/
geometry comparisons and recorded Game-view MP4s follow the completed batch.

The source remains the existing formal Python plant. Ideal localization/aiding,
static solids and ideal support-plane-filtered depth are explicit assumptions.
No realistic GPS/noise, global stability or real-flight safety claim is made.


At interruption, 72/80 primary tasks had been adjudicated: 58 passed, 14 failed. Four additional primary tasks were interrupted and four were not started; the four diagnostic repeats did not run. The raw master manifest retains its pre-interruption RUNNING marker. This document records the interruption without editing raw results.

All 14 failures were in observed-map groups (7 takeoff certificate rejections, 5 landing certificate rejections, 2 no-certified-progress). A separate V2 development protocol now addresses these failures, documented in certificate_development.md. The original frozen V1 batch must not be resumed with changed numerical sources or relabelled using V2 results. Original catalog, source archives, failed flights and incomplete folders are retained.
