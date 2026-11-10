"""One-case regression rerun after restoring exact baseline operation order."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
protocol = json.loads(
    (ROOT / "configs/passive_comparison.json").read_text(encoding="utf-8")
)
protocol["protocol_id"] = "passive_zero_mass_regression_repair_v1"
protocol["parent_run"] = "runs/passive_comparison_v2"
protocol["reason"] = (
    "initial replay differed by 0.992 micrometre, exceeding predeclared 0.1 micrometre position tolerance; preserve original floating-point operation order at zero CoM shift"
)
protocol["variants"] = [protocol["variants"][0]]
with (ROOT / "configs/passive_regression_repair.json").open(
    "x", encoding="utf-8"
) as file:
    json.dump(protocol, file, ensure_ascii=False, indent=2)
