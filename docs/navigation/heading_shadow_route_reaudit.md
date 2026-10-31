# Route post-audit: time representation and early-termination horizon

Declared after the frozen six-run route campaign on 2026-10-31. Original status
POSITION_SHADOW_PHYSICAL_HOLDOUT_FAIL and all measured bytes/source remain intact.
No new physical attempts or numerical flight/monitor threshold changes.

Two checks used unsuitable assumptions: return delivery time was compared with
exact float equality (62.050000000000004 versus 62.05), and the reference auditor
required samples until the planned 134.5 s despite the declared main refusal at
62.105 s. Both required behaviors and the early-stop time were already frozen.

Use the existing 1e-9 s timestamp convention, and pass the predeclared observation
horizon to the independent CSV/RNG reference reconstruction. The primary refusal
must independently match the sensor-rejected event and final committed physical
time at 62.105 s; do not infer a shortened horizon from reference log length.
Default full-duration reference audit remains unchanged. Lost/corrupt reference
samples still fail. Test actual float representation and both complete/truncated
prefixes before this re-audit.

Re-read the six original cases, verify every raw file hash and unchanged production
source, re-evaluate all route/monitor/main/input/reference/cleanup checks, and
preserve the three previously established byte-identical main pairs. Keep a
separate post-audit manifest/source archive and original failure hashes. Claim
DELIVERED_POSITION_ROUTE_POSTAUDIT_PASS only if every corrected audit passes;
it is not another independent experiment or a retrospective original-script PASS.
