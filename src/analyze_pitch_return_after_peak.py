"""Compare the archived baseline, earlier pulse and delayed pulse on the same clock."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_return_pulse import effect, measure
from pitch_double_reversal import pitch_ticks, write_table
from pitch_joint_dwell_turn import samples
from pitch_return_pulse import ROOT, casepath, digest, pitch, read, reference, write


SPEC = ROOT / "configs/pitch_return_after_peak.json"
STYLE = {
    "none": ("无回程修正", "#3C4145", ":"),
    "earlier": ("7.50 s 开始", "#B65018", "--"),
    "delayed": ("7.71 s 开始", "#0072B2", "-"),
}


def cases(spec, out, speed, dt):
    return {
        "none": reference(spec, speed, dt),
        "earlier": casepath(ROOT / spec["timing_reference_run"] / speed, dt),
        "delayed": casepath(out / speed, dt),
    }


def pulse_window(ticks, baseline, knots, period):
    start, stop = [round(t / period) for t in (knots[0], knots[-1])]
    def offset(tick):
        return tick["direction_request_x_N"] - tick["requested_tail_x_N"]
    return np.array([offset(ticks[i]) - offset(baseline[i]) for i in range(start, stop + 1)])


def timing_check(paths, spec, prior, dt):
    plan = read(paths["none"] / "case_plan.json")
    period = plan["task"]["control_dt_s"]
    ticks = {kind: {round(r["time_s"] / period): r for r in pitch_ticks(path)} for kind, path in paths.items()}
    waves = [pulse_window(ticks[kind], ticks["none"], study["pulse"]["knots_s"], period)
             for kind, study in (("earlier", prior), ("delayed", spec))]
    err = float(np.max(np.abs(waves[1] - waves[0])))
    if err > 1e-9:
        raise ValueError(f"Logged additive requests differ after time shift: {err}")
    check = dict(shifted_waveform_max_error_N=err,
                 earlier_request_area_Ns=float(waves[0].sum() * period),
                 delayed_request_area_Ns=float(waves[1].sum() * period))
    servo = read(paths["none"] / "vehicle.json")["servo"]
    base = samples(paths["none"])
    for label, study, kind in (("earlier", prior, "earlier"), ("delayed", spec, "delayed")):
        _, peak, end = study["pulse"]["knots_s"]
        command = ticks["none"][round(peak / period)]["desired_angle_rad"]
        hinge = base[round(peak / dt), 19]
        fraction = np.tanh(servo["angle_gain_per_s"] * np.rad2deg(command - hinge) / servo["rate_command_degps"])
        check[f"base_forward_rate_target_fraction_at_{label}_peak"] = float(fraction)
        end_index = round(end / dt)
        hinge_delta = samples(paths[kind])[end_index, 19] - base[end_index, 19]
        check[f"{label}_hinge_gain_at_own_end_deg"] = float(np.rad2deg(hinge_delta))
    return check


def plot(spec, out, prior):
    dt = spec["steps_s"][0]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.8), layout="constrained")
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        paths = cases(spec, out, speed, dt)
        baseline = samples(paths["none"])
        plan = read(paths["none"] / "case_plan.json")
        cap = 100 * plan["acceptance"]["max_position_error_m"]
        for kind in ("delayed", "earlier", "none"):
            s = samples(paths[kind]) if kind != "none" else baseline
            label, color, style = STYLE[kind]
            ax.plot(s[:, 0], 100 * s[:, 1], color=color, ls=style, lw=1.75, label=label)
            if speed == "slow15" and kind != "none":
                n = min(len(s), len(baseline))
                t = s[:n, 0]
                if not np.array_equal(t, baseline[:n, 0]):
                    raise ValueError("Paired state clocks differ")
                for panel, column, scale, stop in ((axes[1, 0], 1, 100, 10.4), (axes[1, 1], 19, 180/np.pi, 8.8)):
                    mask = (t >= 7.4) & (t <= stop)
                    panel.plot(t[mask], scale * (s[:n, column] - baseline[:n, column])[mask],
                               color=color, ls=style, lw=1.75)
                    panel.set_xlim(7.4, stop)
        for level in (-cap, cap):
            ax.axhline(level, color="#888", ls="-.", lw=.8)
        ax.set(title=title, ylabel="前后位置（cm）", xlim=(0, plan["task"]["end_s"]))
    axes[0, 0].legend(frameon=False, loc="lower center", ncols=3, fontsize=9)
    axes[1, 0].set(title="慢速组相对基线的位置差", ylabel="向前为正（cm）")
    axes[1, 1].set(title="慢速组相对基线的实际尾角差", ylabel="向前为正（°）")
    for ax in axes[1]:
        for kind, study in (("earlier", prior), ("delayed", spec)):
            times = study["pulse"]["knots_s"]
            ax.axvspan(times[0], times[-1], color=STYLE[kind][1], alpha=.09, lw=0)
        ax.axhline(0, lw=.7, color="#777")
    for ax in axes.flat:
        ax.set_xlabel("仿真时间（s）")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.17)
    fig.suptitle("同一 +0.10 N 修正的两种介入时机 · 1 ms 步长")
    fig.savefig(ROOT / "figures" / f"{out.name}.png", dpi=180)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    prior = read(ROOT / spec["timing_reference_run"] / "plan.json")["experiment"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed"):
        raise ValueError("Integration batch is unavailable")
    rows, effects, timing, refinement = [], [], [], {}
    amplitude = max(spec["pulse"]["correction_N"])
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            paths = cases(spec, out, speed, dt)
            metrics = {}
            for kind, path in paths.items():
                row = measure(path, spec, speed, dt, 0. if kind == "none" else amplitude)
                row["hinge_at_delayed_peak_deg"] = row.pop("hinge_at_pulse_peak_deg")
                row["hinge_at_delayed_end_deg"] = row.pop("hinge_at_pulse_end_deg")
                metrics[kind] = dict(timing=kind, **row)
            rows.extend(metrics.values())
            changes = {}
            for source, target in (("none", "earlier"), ("none", "delayed"), ("earlier", "delayed")):
                changes[source, target] = effect(metrics[source], metrics[target])
                effects.append(dict(source_timing=source, target_timing=target, **changes[source, target]))
            earlier = changes["none", "earlier"]["rear_magnitude_reduction_m"]
            later = changes["none", "delayed"]["rear_magnitude_reduction_m"]
            if all(r["completed"] for r in metrics.values()):
                timing.append(dict(speed=speed, dt_s=dt,
                                   earlier_rear_benefit_retained_fraction=later / earlier if earlier > 0 else None,
                                   **timing_check(paths, spec, prior, dt)))
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        result = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        result["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinement[speed] = result
    write_table(out / "comparison.csv", rows)
    write_table(out / "paired_effects.csv", effects)
    write(out / "timing_checks.json", timing)
    write(out / "refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
                         "axes.unicode_minus": False}):
        plot(spec, out, prior)
    primary = [e for e in effects if (e["speed"], e["source_timing"], e["target_timing"]) == ("slow15", "none", "delayed")]
    manifest.update(status="completed", analysis_script_sha256=digest(Path(__file__)),
                    refinement_consistent=all(v["passed"] and v["same_gates"] for v in refinement.values()),
                    slow15_directional_criterion_met=all(e["directional_criterion_met"] for e in primary))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
