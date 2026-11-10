"""Declared after observing the 200 W A/C contrast; isolate carried mass cost."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
p = json.loads(
    (ROOT / "configs/response_momentum_power.json").read_text(encoding="utf-8")
)
p["protocol_id"] = "low_power_mass_ablation_v1"
p["declaration_timing"] = (
    "after primary A/C 200 W results, before this B run; no gain/acceptance changes"
)
p["cases"] = [dict(id="B_full_P200", vehicle="B", physical=dict(power_cap_W=200.0))]
with (ROOT / "configs/low_power_mass_ablation.json").open("x", encoding="utf-8") as f:
    json.dump(p, f, ensure_ascii=False, indent=2)
