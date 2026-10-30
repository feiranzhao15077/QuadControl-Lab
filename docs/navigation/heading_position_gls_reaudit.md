# Post-audit: contradictory envelope-origin labels

Declared after the first correlated-initializer physical campaign on 2026-10-31.
The original manifest remains POSITION_SHADOW_PHYSICAL_HOLDOUT_FAIL, source
archive and raw files unchanged. No new physical attempts, no change to numerical
thresholds or prescribed outcomes, and no claim of a second independent campaign.

All 20 main flights passed; every prescribed result and limit was satisfied,
but final_local_gates_unchanged inherited an exact V1 envelope-origin label.
The newly added correlated_seed_explicit_origin_and_convergence simultaneously
required the different V2 label. Thus positives could never satisfy both checks.
This is an audit implementation error: the frozen protocol already required
the explicit new center. It is separate from the earlier V1 availability failure.

Fix only model-specific label selection; retain seed identity, convergence,
0.02 rad correction, RMS 2, status/availability/window/source/age/cleanup/log
checks. Add a passing new-label fixture and negative old-label, heading-use
and nonconvergence fixtures to prevent regression.

The post-audit re-reads written event and reference logs and manifests, verifies
every recorded physical-file digest, and verifies all measured production sources
are unchanged. Preserve original independent physical/covariance/map/seed checks
and main-trace pair comparisons. Retain the original failure, hash and source
archive alongside the separate post-audit result and source archive.
Only claim CORRELATED_POSITION_PHYSICAL_POSTAUDIT_PASS if all 20 corrected
case audits, 11 main pairs, runtime/source integrity and finite timing pass.
