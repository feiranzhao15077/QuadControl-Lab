"""Measure, compare and plot saved flights without invoking the integrator."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_return_timing import diagnose
from pitch_double_reversal import pitch_ticks, write_table
from pitch_joint_dwell_turn import samples
from pitch_return_pulse import ROOT, SPEC, casepath, digest, pitch, read, reference, write
from pitch_two_knot_additivity import crossing
from pitch_two_knot_amplitude_pair import excursion


def measure(path, spec, speed, dt, amplitude):
    state = samples(path)
    summary = read(path / "summary.json")
    plan = read(path / "case_plan.json")
    t = state[:, 0]
    distance = np.linalg.norm(state[:, 1:4] - [0, 0, plan["task"]["altitude_m"]], axis=1)
    peak = np.argmax(distance)
    if abs(distance[peak] - summary["max_position_error_m"]) > 1e-10:
        raise ValueError(f"3D distance disagrees with flight summary: {path}")
    cap = plan["acceptance"]["max_position_error_m"]
    start = spec["directional_endpoints_from_s"]
    turn = np.flatnonzero((t[1:] >= start) & (state[:-1, 20] < 0) & (state[1:, 20] >= 0)) + 1
    timing = diagnose(path, amplitude, dt, start, cap)
    row = dict(speed=speed, dt_s=dt, return_peak_N=amplitude, source=path.relative_to(ROOT).as_posix(),
               duration_s=t[-1], full_peak_m=distance[peak], full_peak_s=t[peak],
               first_3d_crossing_s=crossing(t, distance, cap), **excursion(state, start),
               hinge_starts_turning_forward_s=t[turn[0]] if turn.size else None,
               command_turns_positive_s=timing["positive_command_s"],
               hinge_turns_positive_s=timing["positive_hinge_s"],
               zero_crossing_lag_s=timing["crossing_time_difference_s"])
    for label, moment in zip(("pulse_peak", "pulse_end"), spec["pulse"]["knots_s"][1:], strict=True):
        idx = round(moment / dt)
        row[f"hinge_at_{label}_deg"] = np.rad2deg(state[idx, 19]) if idx < len(state) else None
    for metric in ("completed", "abort_reason", "task_passed", "max_altitude_error_m", "peak_tilt_deg",
                   "max_attitude_tracking_error_deg", "peak_power_W", "electrical_energy_J",
                   "final_position_error_m", "final_speed_mps", "final_tilt_deg", "final_rate_radps"):
        row[metric] = summary[metric]
    row.update({f"gate_{k}": v for k, v in summary["checks"].items()})
    return row


def effect(baseline, pulse):
    covered = all(r["completed"] and r["post_turn_max_x_m"] is not None
                  and r["subsequent_min_x_m"] is not None for r in (baseline, pulse))
    forward = rear_reduction = None
    if covered:
        forward = pulse["post_turn_max_x_m"] - baseline["post_turn_max_x_m"]
        rear_reduction = abs(baseline["subsequent_min_x_m"]) - abs(pulse["subsequent_min_x_m"])
    return dict(speed=pulse["speed"], dt_s=pulse["dt_s"], baseline=baseline["source"], pulse=pulse["source"],
                forward_increase_m=forward, rear_magnitude_reduction_m=rear_reduction,
                full_peak_reduction_m=baseline["full_peak_m"] - pulse["full_peak_m"] if covered else None,
                change_peak_power_W=pulse["peak_power_W"] - baseline["peak_power_W"],
                change_energy_J=pulse["electrical_energy_J"] - baseline["electrical_energy_J"] if covered else None,
                directional_criterion_met=bool(covered and forward <= 0 and rear_reduction > 0))


def plot(spec, out):
    dt = spec["steps_s"][0]
    begin, _, end = spec["pulse"]["knots_s"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.8), layout="constrained")
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        base = reference(spec, speed, dt)
        new = casepath(out / speed, dt)
        limit = read(base / "case_plan.json")["acceptance"]["max_position_error_m"] * 100
        for p, color, style, label in ((new, "#0072B2", "-", "加回程修正"),
                                      (base, "#B24B16", "--", "原轨迹")):
            s = samples(p)
            ax.plot(s[:, 0], s[:, 1] * 100, color=color, ls=style, lw=1.65, label=label)
        for y in (-limit, limit):
            ax.axhline(y, color="#656565", ls=":", lw=1)
        ax.set(title=title, ylabel="前后位置（cm）", xlim=(0, read(base / "case_plan.json")["task"]["end_s"]))
        ax.legend(frameon=False, loc="lower left", ncol=2)

    base = reference(spec, "slow15", dt)
    new = casepath(out / "slow15", dt)
    old_state, new_state = samples(base), samples(new)
    n = min(len(old_state), len(new_state))
    old_state, new_state = old_state[:n], new_state[:n]
    t = old_state[:, 0]
    delta_x = 1000 * (new_state[:, 1] - old_state[:, 1])
    ax = axes[1, 0]
    ax.axhline(0, color="#666", lw=.7)
    ax.plot(t, delta_x, color="#0072B2", lw=1.7)
    extrema = excursion(old_state, spec["directional_endpoints_from_s"])
    for key, marker, label in (("post_turn_max_x_time_s", "o", "原前冲峰时刻"),
                               ("subsequent_min_x_time_s", "s", "原后摆峰时刻")):
        when = extrema[key]
        if when is not None:
            ax.plot(when, delta_x[round(when / dt)], marker=marker, color="#874014", ms=5, label=label)
    ax.set(title="慢速组位置差（修正后减原轨迹）", ylabel="向前为正（mm）", xlim=(7.35, 10.5))
    ax.legend(frameon=False, fontsize=8)
    ax = axes[1, 1]
    ticks = [pitch_ticks(p) for p in (base, new)]
    count = min(map(len, ticks))
    commands = [np.array([r["desired_angle_rad"] for r in rows[:count]]) for rows in ticks]
    ax.step([r["time_s"] for r in ticks[0][:count]], np.rad2deg(commands[1] - commands[0]),
            where="post", color="#777", ls="--", lw=1.3, label="目标尾角差")
    ax.plot(t, np.rad2deg(new_state[:, 19] - old_state[:, 19]), color="#0072B2", lw=1.8, label="实际尾角差")
    ax.set(title="慢速组尾角差（修正后减原轨迹）", ylabel="向前为正（°）", xlim=(7.38, 8.85))
    ax.legend(frameon=False, fontsize=8)
    for ax in axes.flat:
        ax.axvspan(begin, end, color="#398B77", alpha=.15, lw=0)
        ax.set_xlabel("仿真时间（s）")
        ax.grid(axis="y", alpha=.17)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("一次回程修正的配对轨迹 · 1 ms 步长 · 阴影为修正时段")
    fig.savefig(ROOT / "figures" / f"{out.name}.png", dpi=180)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed"):
        raise ValueError("Missing completed integration batch")
    rows, effects, refinement = [], [], {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            baseline = measure(reference(spec, speed, dt), spec, speed, dt, 0.)
            pulse = measure(casepath(out / speed, dt), spec, speed, dt, max(spec["pulse"]["correction_N"]))
            rows.extend((baseline, pulse))
            effects.append(effect(baseline, pulse))
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        check = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        check["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinement[speed] = check
    write_table(out / "comparison.csv", rows)
    write_table(out / "paired_effects.csv", effects)
    write(out / "refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
                         "axes.unicode_minus": False}):
        plot(spec, out)
    manifest.update(status="completed", analysis_script_sha256=digest(Path(__file__)),
                    refinement_consistent=all(v["passed"] and v["same_gates"] for v in refinement.values()),
                    slow15_directional_criterion_met=all(r["directional_criterion_met"]
                                                         for r in effects if r["speed"] == "slow15"))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
