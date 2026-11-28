"""Compare opposite early pulses and check endpoint predictions frozen before flight."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_pre_crossing_brake import differences, endpoints
from pitch_double_reversal import write_table
from pitch_joint_dwell_turn import samples
from pitch_return_pulse import ROOT, casepath, digest, pitch, read, reference, write


SPEC = ROOT / "configs/pitch_pre_crossing_relief.json"
STYLE = {
    "baseline": ("已有回程修正", "#45494C", ":"),
    "negative": ("前段 −0.10 N", "#B5561C", "--"),
    "positive": ("前段 +0.10 N", "#006AA7", "-"),
}


def case_paths(spec, out, speed, dt):
    return {
        "baseline": reference(spec, speed, dt),
        "negative": casepath(ROOT / spec["negative_run"] / speed, dt),
        "positive": casepath(out / speed, dt),
    }


def check_forecast(spec, key, rows):
    entries = []
    for metric, predicted in spec["endpoint_predictions"][key].items():
        expected = 2 * rows["baseline"][metric] - rows["negative"][metric]
        if not np.isclose(expected, predicted, rtol=0, atol=1e-12):
            raise ValueError(f"Frozen reference endpoints differ: {key}, {metric}")
        actual = rows["positive"][metric] if rows["positive"]["completed"] else None
        entries.append(dict(case=key, metric=metric, prediction=predicted, actual=actual,
                            actual_minus_prediction=actual - predicted if actual is not None else None))
    return entries


def plot(spec, out):
    dt = spec["steps_s"][0]
    fig, axes = plt.subplots(2, 2, figsize=(10.6, 6.7), layout="constrained")
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        paths = case_paths(spec, out, speed, dt)
        plan = read(paths["baseline"] / "case_plan.json")
        cap = 100 * plan["acceptance"]["max_position_error_m"]
        for kind, path in paths.items():
            s = samples(path)
            label, color, style = STYLE[kind]
            ax.plot(s[:, 0], s[:, 1] * 100, ls=style, color=color, lw=1.65, label=label)
            if speed == "slow15":
                for zoom, lo, hi in ((axes[1, 0], 7.15, 8.20), (axes[1, 1], 8.7, 9.75)):
                    mask = (s[:, 0] >= lo) & (s[:, 0] <= hi)
                    zoom.plot(s[mask, 0], s[mask, 1] * 100, ls=style, color=color, lw=1.8)
                    zoom.set_xlim(lo, hi)
        for boundary in (-cap, cap):
            ax.axhline(boundary, color="#777", lw=.8, ls="-.")
        ax.axvspan(spec["pulse"]["knots_s"][0], spec["pulse"]["knots_s"][-1], color="#718A76", alpha=.15, lw=0)
        ax.set(title=title, xlim=(0, plan["task"]["end_s"]))
    axes[0, 0].legend(frameon=False, fontsize=9)
    predicted = spec["endpoint_predictions"][casepath(out / "slow15", dt).name]
    for ax, key, title, boundary in (
        (axes[1, 0], "post_turn_max_x_m", "慢速组前冲", cap),
        (axes[1, 1], "subsequent_min_x_m", "慢速组后摆", -cap),
    ):
        ax.axhline(boundary, color="#555", ls="-.", lw=.9, label="位置边界")
        ax.axhline(100 * predicted[key], color="#865996", ls="--", lw=1.0, label="运行前预测的峰值")
        ax.set_title(title)
    axes[1, 1].legend(frameon=False, fontsize=8)
    for ax in axes.flat:
        ax.set(xlabel="仿真时间（s）", ylabel="前后位置（cm）")
        ax.grid(axis="y", alpha=.15)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("第 5.70 s 前段修正的方向对照 · 1 ms 实算轨迹")
    fig.savefig(ROOT / "figures" / f"{out.name}.png", dpi=175)
    plt.close(fig)


def main():
    config = read(SPEC)
    out = ROOT / "runs" / config["study_id"]
    spec = read(out / "plan.json")["experiment"]
    manifest = read(out / "manifest.json")
    negative = ROOT / spec["negative_run"]
    prior = read(negative / "plan.json")["experiment"]
    if spec != config or manifest["status"] not in ("integrations_finished", "completed"):
        raise ValueError("Flight conditions or manifest do not match")
    if digest(negative / "comparison.csv") != spec["forecast_source_sha256"]:
        raise ValueError("Frozen forecast source has changed")
    keys = ("reference_run", "reference_prefix", "inherited_early_law", "steps_s", "speeds")
    if (any(prior[k] != spec[k] for k in keys) or prior["pulse"]["knots_s"] != spec["pulse"]["knots_s"]
            or [-a for a in prior["pulse"]["correction_N"]] != spec["pulse"]["correction_N"]):
        raise ValueError("Unmatched opposite-pulse reference")
    records, changes, forecast, refinement = [], [], [], {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            paths = case_paths(spec, out, speed, dt)
            rows = {}
            for kind, amp in (("baseline", 0.), ("negative", prior["pulse"]["correction_N"][1]),
                              ("positive", spec["pulse"]["correction_N"][1])):
                rows[kind] = dict(condition=kind, **endpoints(paths[kind], spec, speed, dt, amp))
            for f in ("case_plan.json", "vehicle.json"):
                if read(paths["negative"] / f) != read(paths["positive"] / f):
                    raise ValueError(f"Different paired conditions: {speed}, {dt}, {f}")
            records.extend(rows.values())
            changes.append(differences(rows["baseline"], rows["positive"]))
            forecast.extend(check_forecast(spec, paths["positive"].name, rows))
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        result = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        result["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinement[speed] = result
    write_table(out / "comparison.csv", records)
    write_table(out / "paired_effects.csv", changes)
    write_table(out / "prediction_errors.csv", forecast)
    write(out / "refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(spec, out)
    slow = [c for c in changes if c["speed"] == "slow15"]
    manifest.update(status="completed", negative_run=spec["negative_run"],
                    analysis_script_sha256=digest(Path(__file__)),
                    refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinement.values()),
                    slow15_directional_criterion_met=len(slow) == len(spec["steps_s"]) and all(c["directional_criterion_met"] for c in slow))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
