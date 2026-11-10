"""Declared follow-up after primary results; assess uncertainty, no retuning."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
p = json.loads((ROOT / "configs/powered_fixed_tail.json").read_text(encoding="utf-8"))
p["protocol_id"] = "powered_fixed_tail_sensitivity_v1"
p["timing"] = (
    "declared after primary 10-case results: check reaction uncertainty, actuator capacity and equal motor lag; no gain/acceptance changes"
)
p["cases"] = [
    dict(
        id="tilt180_all60ms", motor_lag_s=0.06, tail=dict(tilt_deg=180, tail_lag_s=0.06)
    ),
    dict(id="tilt180_kappa008", tail=dict(tilt_deg=180, kappa_m=0.008)),
    dict(id="tilt180_kappa020", tail=dict(tilt_deg=180, kappa_m=0.020)),
    dict(id="tilt180_cap1N", tail=dict(tilt_deg=180, tail_cap_N=1.0)),
]
with (ROOT / "configs/powered_fixed_tail_sensitivity.json").open(
    "x", encoding="utf-8"
) as file:
    json.dump(p, file, ensure_ascii=False, indent=2)
