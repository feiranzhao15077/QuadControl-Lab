import hashlib
from pathlib import Path

import numpy as np

from analyze_passive import read_json, samples, write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/powered_fixed_tail_sensitivity_v1"
OUT = ROOT / "runs/powered_fixed_tail_sensitivity_analysis_v1"
OUT.mkdir(exist_ok=False)
rows = []
for summary in read_json(DATA / "summary.json"):
    folder = DATA / summary["id"]
    cfg = read_json(folder / "conditions.json")
    a, ac = samples(folder / "physics.npz")
    b, bc = samples(folder / "tail_physics.npz")
    tail = cfg["tail"]
    old = np.r_[0.0, b[:-1, 3]]
    expected = old + cfg["physics_dt_s"] / tail["tail_lag_s"] * (
        np.sqrt(b[:, 1] / tail["tail_cap_N"]) - old
    )
    checks = dict(
        finite=bool(np.isfinite(a).all() and np.isfinite(b).all()),
        same_clock=bool(np.array_equal(a[:, 0], b[:, 0])),
        tail_lag=bool(np.allclose(b[:, 3], expected, atol=1e-12, rtol=0)),
        bounds=bool(
            b[:, 1:3].min() >= -1e-9 and b[:, 1:3].max() <= tail["tail_cap_N"] + 1e-7
        ),
        thrust_law=bool(
            np.allclose(b[:, 2], tail["tail_cap_N"] * b[:, 3] ** 2, atol=1e-12)
        ),
        moment_sum=bool(
            np.allclose(
                a[:, [ac.index(k) for k in ["tx_Nm", "ty_Nm", "tz_Nm"]]] + b[:, 7:10],
                b[:, 10:13],
                atol=1e-12,
            )
        ),
    )
    rows.append(
        dict(
            id=summary["id"],
            passed=summary["passed"],
            failed_checks=[k for k, v in summary["checks"].items() if not v],
            height_loss_m=summary["max_altitude_loss_m"],
            inverted_error_deg=summary["inversion_max_error_deg"],
            inverted_rate_radps=summary["inversion_max_rate_radps"],
            tail_peak_N=summary["tail_peak_N"],
            audit=checks,
        )
    )
write_json(OUT / "summary.json", rows)
mechanism = {}
for name in ["off_regression", "tilt180_nominal"]:
    folder = ROOT / "runs/powered_fixed_tail_v1" / name
    a, ac = samples(folder / "physics.npz")
    b, bc = samples(folder / "tail_physics.npz")
    q = a[:, 7:11]
    rzz = 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)
    rzx = 2 * (q[:, 1] * q[:, 3] - q[:, 0] * q[:, 2])
    world_z = rzz * b[:, 13] + rzx * b[:, 4]
    active = (a[:, 0] >= 2.5) & (a[:, 0] < 3.95)
    mechanism[name] = dict(
        downward_actuator_impulse_Ns=float(
            np.maximum(-world_z[active], 0).sum() * 0.001
        ),
        definition="integral max(-world_vertical_ACTUATOR_force,0) over 2.5<=t<3.95; gravity excluded",
    )
write_json(
    OUT / "validation.json",
    dict(
        all_checks_passed=all(all(r["audit"].values()) for r in rows),
        mechanism=mechanism,
    ),
)
paths = [p for p in DATA.rglob("*") if p.is_file()] + [Path(__file__)]
write_json(
    OUT / "provenance.json",
    {
        str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in paths
    },
)
print(rows)
print(mechanism)
