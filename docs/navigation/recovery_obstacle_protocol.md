# Isolated descent-obstacle regression supplement

## 📋 Declared before the additional flight — 2026-10-28

The original twelve-task revision campaign remains FAILED because its
`blocked_descent` box also obstructed the initial bootstrap volume: it refused
takeoff at 3.01 s. This was not the intended descent-negative test. Retain that
manifest, source archive, flight and audit error without replacing them.

Append exactly one case `blocked_descent_after_navigation`, using the same west/east
forest and noise seeds as the existing `revision_1_57` task. Primary loss remains
57 s. Freeze a low box at min (-3.3,-1.3,0), max (-2.7,-0.7,0.55) m, below the
nominal stopped endpoint (-3,-1,2.5) and outside the takeoff swept volume. These
values are a deliberate negative-test injection into a used regression case,
not independent scene selection or evidence of generalized capability.

Before flight, require measured static scans to admit initial bootstrap/takeoff
and reject descent at the nominal endpoint. Freeze the new fixture and source.
Check AST equality of all four physical algorithm definitions against the original
campaign archive, and byte equality for all other controller/core/estimation/
simulation/navigation files. The only runtime changes are isolated fixture dispatch
and its provenance. No physical algorithm, estimator, sensor model or gate changes.

Run this single additional flight and the same independent revision auditor.
Require actual NAVIGATE before the primary loss, a validated backup switch, a
fresh stable scan and rejected EMERGENCY_LAND certification, without any LAND
transition or new control/physics commit after refusal. Never count takeoff refusal
as descent refusal. Do not rerun the other eleven successful evidence cases.

The original repeat and nine landing proofs remain attached to their original
source archive. Report thirteen total attempts, one misconfigured descent-negative
fixture and twelve intended evidence cases (nine landings, three refusals) only
if this supplemental case independently passes. All original mission statuses
remain FAILED. This is development regression, not new independent acceptance.
