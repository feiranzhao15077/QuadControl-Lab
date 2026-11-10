"""Preserve the failed strict check and verify the one-case source-order repair."""

import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np

from analyze_passive import ROOT, differences, read_json, write_json

OUT = ROOT / "runs/passive_regression_verification_v1"
OUT.mkdir(exist_ok=False)
current = ROOT / "runs/passive_regression_repair_v1/baseline_replay/nominal/physics.npz"
prior = ROOT / "runs/baseline_closed_loop_dev_v1/nominal/physics.npz"
limits = read_json(ROOT / "configs/passive_comparison.json")["baseline_regression"]
result = differences(current, prior)
result["checks"] = {key: result[key] <= value for key, value in limits.items()}
result["passed"] = all(result["checks"].values())
with np.load(current) as a, np.load(prior) as b:
    result["all_physics_samples_bitwise_equal"] = bool(
        np.array_equal(a["samples"], b["samples"])
    )
result["failed_check_retained_at"] = "runs/passive_analysis_v1/validation.json"
result["rerun_scope"] = "one zero-mass nominal case only; nonzero CG branches unchanged"
result["source_commit"] = subprocess.check_output(
    ["git", "rev-parse", "HEAD"],
    cwd=ROOT / "quadcontrol_worktree",
    text=True,
).strip()
result["inputs_sha256"] = {
    str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
    for path in [
        current,
        prior,
        Path(__file__).resolve(),
        ROOT / "src/analyze_passive.py",
    ]
}
write_json(OUT / "validation.json", result)
(OUT / "check_passive_regression.py").write_bytes(Path(__file__).read_bytes())
print(json.dumps(result, ensure_ascii=False, indent=2))
if not result["passed"]:
    raise SystemExit("Repair does not satisfy the original declared regression bounds")
