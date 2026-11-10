import json
import sys
from pathlib import Path

from analyze_passive import differences, read_json, write_json

ROOT = Path(__file__).resolve().parents[1]
if "--prepare" in sys.argv:
    p = read_json(ROOT / "configs/response_momentum_power.json")
    p["protocol_id"] = "low_power_near_boundary_step_check"
    p["declaration_timing"] = (
        "after A200 showed only 0.021m height-budget margin; no retuning, one diagnostic rerun"
    )
    p["cases"] = [
        dict(
            id="A_P200_dt_half",
            vehicle="A",
            physics_dt_s=0.0005,
            physical=dict(power_cap_W=200.0),
        )
    ]
    with (ROOT / "configs/low_power_step_check.json").open("x", encoding="utf-8") as f:
        json.dump(p, f, ensure_ascii=False, indent=2)
else:
    first = ROOT / "runs/response_momentum_power_v2/A_full_P200"
    second = ROOT / "runs/low_power_step_check_v1/A_P200_dt_half"
    diff = differences(first / "physics.npz", second / "physics.npz")
    a, b = read_json(first / "summary.json"), read_json(second / "summary.json")
    diff.update(
        first_passed=a["passed"],
        half_step_passed=b["passed"],
        first_height_loss_m=a["max_altitude_loss_m"],
        half_step_height_loss_m=b["max_altitude_loss_m"],
        half_step_peak_electric_W=b["peak_model_electric_W"],
    )
    diff["within_declared_diagnostics"] = (
        diff["max_position_difference_m"] <= 0.04
        and diff["max_attitude_difference_deg"] <= 0.4
        and diff["max_body_rate_difference_radps"] <= 0.15
    )
    out = ROOT / "runs/low_power_step_check_analysis_v1"
    out.mkdir(exist_ok=False)
    write_json(out / "validation.json", diff)
    (out / "check_low_power_step.py").write_bytes(Path(__file__).read_bytes())
    print(json.dumps(diff, indent=2))
