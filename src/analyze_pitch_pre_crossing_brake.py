"""Read the four braking pairs and separate position at turn end from later travel."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_return_pulse import measure
from pitch_double_reversal import write_table
from pitch_joint_dwell_turn import samples
from pitch_return_pulse import ROOT, casepath, digest, pitch, read, reference, write


SPEC = ROOT / "configs/pitch_pre_crossing_brake.json"


def endpoints(path, spec, speed, dt, added):
    row = measure(path, spec, speed, dt, added)
    row["added_brake_peak_N"] = row.pop("return_peak_N")
    state = samples(path)
    t, x = state[:, 0], state[:, 1]
    turn_end = spec["directional_endpoints_from_s"]
    early = (t >= spec["inherited_early_law"]["knots_s"][0]) & (t <= turn_end)
    row.update(early_min_x_m=float(x[early].min()) if early.any() else None,
               x_at_turn_end_m=None, vx_at_turn_end_mps=None,
               net_advance_to_forward_peak_m=None, travel_to_forward_peak_m=None)
    i = round(turn_end / dt)
    if i < len(t) and row["post_turn_max_x_time_s"] is not None:
        j = round(row["post_turn_max_x_time_s"] / dt)
        row.update(x_at_turn_end_m=x[i], vx_at_turn_end_mps=state[i, 4],
                   net_advance_to_forward_peak_m=x[j] - x[i],
                   travel_to_forward_peak_m=float(np.abs(np.diff(x[i:j+1])).sum()))
    return row


def differences(base, new):
    keys = ("post_turn_max_x_m", "subsequent_min_x_m", "full_peak_m", "early_min_x_m",
            "x_at_turn_end_m", "vx_at_turn_end_mps", "net_advance_to_forward_peak_m",
            "hinge_at_pulse_peak_deg", "hinge_at_pulse_end_deg", "peak_power_W", "electrical_energy_J")
    valid = base["completed"] and new["completed"]
    changes = {f"delta_{key}": new[key] - base[key] if valid and None not in (base[key], new[key]) else None
               for key in keys}
    f, r = changes["delta_post_turn_max_x_m"], changes["delta_subsequent_min_x_m"]
    # Rear endpoint is signed x; a less negative trough is an improvement.
    meets = (f is not None and r is not None and f < 0 and
             max(0., -new["subsequent_min_x_m"]) <= max(0., -base["subsequent_min_x_m"]))
    return dict(speed=new["speed"], dt_s=new["dt_s"], baseline=base["source"], candidate=new["source"],
                directional_criterion_met=bool(meets), **changes)


def plot(spec, out):
    dt = spec["steps_s"][0]
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.4), layout="constrained")
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        ref = reference(spec, speed, dt)
        old = samples(ref)
        new = samples(casepath(out / speed, dt))
        plan = read(ref / "case_plan.json")
        cap = 100 * plan["acceptance"]["max_position_error_m"]
        ax.plot(new[:, 0], new[:, 1] * 100, color="#0072B2", lw=1.8, label="增加前段制动")
        ax.plot(old[:, 0], old[:, 1] * 100, color="#A74D19", ls="--", lw=1.5, label="已有回程修正")
        for y in (-cap, cap):
            ax.axhline(y, color="#666", lw=.8, ls=":")
        ax.set(title=title, ylabel="前后位置（cm）", xlim=(0, plan["task"]["end_s"]))
        if speed == "slow15":
            n = min(len(old), len(new))
            t = old[:n, 0]
            if not np.array_equal(t, new[:n, 0]):
                raise ValueError("Paired trajectory clocks differ")
            for panel, col, scale, end, name, unit in (
                (axes[1, 0], 1, 100, 10.5, "慢速组位置差", "cm"),
                (axes[1, 1], 4, 100, 7.8, "慢速组速度差", "cm/s"),
            ):
                mask = (t >= 5.3) & (t <= end)
                panel.plot(t[mask], (new[:n, col] - old[:n, col])[mask] * scale, c="#0072B2")
                panel.axhline(0, c="#777", lw=.7)
                panel.axvline(spec["directional_endpoints_from_s"], c="#555", lw=.8, ls=":")
                panel.set(title=name, ylabel=f"新方案减对照（{unit}）", xlim=(5.3, end))
    axes[0, 0].legend(frameon=False, loc="upper left")
    for ax in axes.flat:
        start, _, end = spec["pulse"]["knots_s"]
        ax.axvspan(start, end, color="#537E70", lw=0, alpha=.15)
        ax.set_xlabel("仿真时间（s）")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.16)
    fig.suptitle("首次越线前的尾桨制动 · 1 ms 仿真 · 阴影为新增修正时段")
    fig.savefig(ROOT / "figures" / f"{out.name}.png", dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed"):
        raise ValueError("Integrations unavailable")
    rows, effects, refinement = [], [], {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            base = endpoints(reference(spec, speed, dt), spec, speed, dt, 0.)
            new = endpoints(casepath(out / speed, dt), spec, speed, dt, min(spec["pulse"]["correction_N"]))
            rows.extend((base, new))
            effects.append(differences(base, new))
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        result = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        result["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinement[speed] = result
    write_table(out / "comparison.csv", rows)
    write_table(out / "paired_effects.csv", effects)
    write(out / "refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(spec, out)
    manifest.update(status="completed", analysis_script_sha256=digest(Path(__file__)),
                    refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinement.values()),
                    slow15_directional_criterion_met=all(e["directional_criterion_met"] for e in effects if e["speed"] == "slow15"))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
