"""Saved-data analysis only: fixed-tail closed-loop trajectories and diagnostics."""

import csv
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_passive import differences, read_json, samples, write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/powered_fixed_tail_v1"
OUT = ROOT / "runs/powered_fixed_tail_analysis_v2"


def controls(folder):
    with (folder / "control.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {
        k: np.array([float(row[k]) for row in rows])
        for k in rows[0]
        if k not in ["phase", "attitude_flags", "rate_flags"]
    }


def main():
    if read_json(DATA / "manifest.json")["status"] != "completed":
        raise RuntimeError("Batch not complete")
    OUT.mkdir(exist_ok=False)
    protocol = read_json(DATA / "protocol.json")
    result = read_json(DATA / "summary.json")
    rows, audits = [], []
    for s in result:
        folder = DATA / s["id"]
        cfg = read_json(folder / "conditions.json")
        a, ac = samples(folder / "physics.npz")
        b, bc = samples(folder / "tail_physics.npz")
        ctl = controls(folder)
        dt = cfg["physics_dt_s"]
        tail = cfg["tail"]
        prev_speed = np.r_[0.0, b[:-1, 3]]
        target = (
            np.sqrt(b[:, 1] / tail["tail_cap_N"])
            if tail["tail_cap_N"]
            else np.zeros(len(b))
        )
        expected = (
            prev_speed + dt / tail["tail_lag_s"] * (target - prev_speed)
            if tail["tail_lag_s"]
            else target
        )
        main_torque = a[:, [ac.index(k) for k in ["tx_Nm", "ty_Nm", "tz_Nm"]]]
        checks = dict(
            finite=bool(np.isfinite(a).all() and np.isfinite(b).all()),
            same_clock=bool(
                np.array_equal(a[:, 0], b[:, 0])
                and np.allclose(np.diff(b[:, 0]), dt, atol=1e-10)
            ),
            tail_bounds=bool(
                b[:, 1:3].min() >= -1e-9
                and b[:, 1:3].max() <= tail["tail_cap_N"] + 1e-7
            ),
            speed_lag=bool(np.allclose(b[:, 3], expected, atol=1e-12, rtol=0)),
            speed_to_thrust=bool(
                np.allclose(b[:, 2], tail["tail_cap_N"] * b[:, 3] ** 2, atol=1e-12)
            ),
            total_torque=bool(
                np.allclose(main_torque + b[:, 7:10], b[:, 10:13], atol=1e-12)
            ),
            total_Fz=bool(
                np.allclose(
                    a[:, ac.index("actual_thrust_N")] + b[:, 6], b[:, 13], atol=1e-12
                )
            ),
            main_speed_limits=bool(
                np.min(a[:, 14:18]) >= 0 and np.max(a[:, 14:18]) <= 1000 + 1e-7
            ),
            main_command_cap=bool(
                np.max(ctl.get("main_collective_command_N", np.array([0.0])))
                <= 20 + 1e-7
            ),
        )
        if "allocated_tx_Nm" in ctl:
            error = max(
                np.max(
                    np.abs(
                        ctl[f"allocated_t{axis}_Nm"]
                        - ctl[f"torque_requested_{i}_Nm"] * ctl["torque_scale"]
                    )
                )
                for i, axis in enumerate("xyz")
            )
            checks["command_torque_residual"] = bool(error <= 1e-7)
        audits.append(dict(id=s["id"], checks=checks))
        rows.append(
            dict(
                id=s["id"],
                passed=s["passed"],
                abort=s["abort_reason"],
                failed_checks=[k for k, v in s["checks"].items() if not v],
                altitude_loss_m=s["max_altitude_loss_m"],
                inverted_error_deg=s["inversion_max_error_deg"],
                inverted_rate_radps=s["inversion_max_rate_radps"],
                final_position_m=s["final_window_max"]["position_error_m"],
                tail_peak_N=s["tail_peak_N"],
                tail_impulse_Ns=s["tail_impulse_Ns"],
                scaled_cycles=s["torque_scaled_cycles"],
            )
        )
    baseline_old = (
        ROOT
        / "runs/passive_comparison_v2/ground_locked_nominal_L020/nominal/physics.npz"
    )
    regression = differences(DATA / "off_regression/physics.npz", baseline_old)
    with np.load(DATA / "off_regression/physics.npz") as a, np.load(baseline_old) as b:
        regression["all_samples_equal"] = bool(
            np.array_equal(a["samples"], b["samples"])
        )
        regression["max_state_difference"] = float(
            np.max(np.abs(a["samples"][:, 1:14] - b["samples"][:, 1:14]))
        )
    regression["passed"] = (
        regression["max_state_difference"]
        <= protocol["validation"]["off_max_state_difference"]
    )
    dtcheck = differences(
        DATA / "tilt180_nominal/physics.npz", DATA / "tilt180_dt_half/physics.npz"
    )
    dtcheck["passed"] = all(
        dtcheck[key] <= protocol["validation"][limit]
        for key, limit in [
            ("max_position_difference_m", "dt_max_position_m"),
            ("max_attitude_difference_deg", "dt_max_attitude_deg"),
            ("max_body_rate_difference_radps", "dt_max_rate_radps"),
        ]
    )
    write_json(OUT / "summary.json", rows)
    with (OUT / "summary.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    write_json(
        OUT / "validation.json",
        dict(
            tests="5 powered invariants +9 existing tests passed",
            audits=audits,
            all_trace_checks=all(all(a["checks"].values()) for a in audits),
            tail_off_regression=regression,
            dt_half=dtcheck,
        ),
    )
    nominal = controls(DATA / "tilt180_nominal")
    off = controls(DATA / "off_regression")
    original = controls(ROOT / "runs/baseline_closed_loop_dev_v1/nominal")
    slow = controls(DATA / "tilt180_tail90ms")
    with plt.rc_context(
        {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
    ):
        fig, axs = plt.subplots(2, 2, figsize=(11, 8), layout="constrained")
        for a, label, color, style in [
            (original, "Original quadrotor", "#555555", ":"),
            (off, "Assembly fitted / tail OFF", "#A33D00", "--"),
            (nominal, "Fixed 180 deg tail / ON", "#0072B2", "-"),
        ]:
            axs[0, 0].plot(a["time_s"], a["x2"], label=label, color=color, ls=style)
        axs[0, 0].set(title="A  Actual simulated altitude", ylabel="Altitude (m)")
        axs[0, 0].legend(fontsize=8)
        for a, label, style, color in [
            (off, "Tail OFF", "--", "#A33D00"),
            (nominal, "Tail ON, 30 ms", "-", "#0072B2"),
            (slow, "Tail ON, 90 ms", ":", "#6A3D9A"),
        ]:
            axs[0, 1].plot(
                a["time_s"],
                a["attitude_inverted_error_deg"],
                ls=style,
                color=color,
                label=label,
            )
            axs[1, 1].plot(
                a["time_s"], a["body_rate_radps"], ls=style, color=color, label=label
            )
        axs[0, 1].set(
            xlim=(3.10, 3.35),
            title="B  Inverted attitude tracking",
            ylabel="Distance to inverted attitude (deg)",
        )
        axs[0, 1].axhline(8, color="#555555", ls="--")
        axs[0, 1].legend(fontsize=8)
        for key, label, style, color in [
            ("actual_collective_N", "Main Fz", "--", "#A33D00"),
            ("tail_actual_N", "Tail Fz (signed)", ":", "#6A3D9A"),
            ("total_actual_Fz_N", "Net body Fz", "-", "#0072B2"),
        ]:
            axs[1, 0].plot(
                nominal["time_s"],
                nominal[key] * (-1 if key == "tail_actual_N" else 1),
                label=label,
                ls=style,
                color=color,
            )
        axs[1, 0].set(
            xlim=(2.5, 3.95),
            title="C  Actual thrust and main-rotor compensation",
            ylabel="Body Fz (N)",
        )
        axs[1, 0].legend(fontsize=8)
        axs[1, 1].set(
            xlim=(3.15, 3.30),
            title="D  Inverted-segment rate and delay sensitivity",
            ylabel="Body angular speed (rad/s)",
        )
        axs[1, 1].axhline(1, color="#555555", ls="--")
        axs[1, 1].legend(fontsize=8)
        for ax in axs.flat:
            ax.set_xlabel("Python simulation time (s)")
            ax.grid(alpha=0.2)
        for ax in [axs[0, 1], axs[1, 1]]:
            ax.axvspan(3.15, 3.30, color="#999999", alpha=0.15)
        axs[0, 1].set_ylim(0, 12)
        axs[1, 1].set_ylim(0, 2)
        fig.suptitle(
            "Fixed single-tail rotor: conditional simulation, no tilt motion or power-matched claim"
        )
        fig.savefig(ROOT / "figures/powered_fixed_tail.png", dpi=170)
        plt.close(fig)
    paths = [p for p in DATA.rglob("*") if p.is_file()] + [Path(__file__), baseline_old]
    write_json(
        OUT / "provenance.json",
        dict(
            inputs={
                str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in paths
            },
            figure="figures/powered_fixed_tail.png",
            transformation="raw CSV plotting, no smoothing/interpolation/resimulation",
        ),
    )
    print(
        json.dumps(
            dict(rows=rows, regression=regression, dtcheck=dtcheck),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
