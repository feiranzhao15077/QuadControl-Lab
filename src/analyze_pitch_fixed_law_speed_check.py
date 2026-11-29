"""Compare absolute pitch-task gates at individual plant speeds without rerunning flights."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_prepeak_thrust_dip import early_data
from pitch_double_reversal import write_table
from pitch_fixed_law_speed_check import ROOT, SPEC, casepath, digest, pitch, read, write
from pitch_joint_dwell_turn import samples


def record_case(path, name, scale, dt, origin, control):
    plan = read(path / "case_plan.json")
    if read(path / "controller_plan.json") != control:
        raise ValueError(f"Unexpected controller in {path.name}")
    law = {"law": control["prepeak_thrust_dip"]}
    row, _, _, states = early_data(path, name, dt, "candidate", law)
    row.pop("kind")
    row.update(origin=origin, physical_scale=scale, slowdown_pct=round(100*(1-scale), 3),
               command_rate_degps=plan["servo"]["rate_command_degps"],
               no_load_degps=plan["servo"]["no_load_degps"],
               position_margin_m=plan["acceptance"]["max_position_error_m"] - row["full_peak_m"])
    row["failed_gates"] = "|".join(k.removeprefix("gate_") for k,v in row.items() if k.startswith("gate_") and not v)
    first = row["first_cross_s"]
    idx = round(first/dt) if first is not None else None
    row["x_at_first_cross_m"] = states[idx,1] if idx is not None else None
    row["vx_at_first_cross_mps"] = states[idx,4] if idx is not None else None
    idx = round(row["full_peak_s"]/dt)
    row["x_at_full_peak_m"] = states[idx,1]
    snapshots = []
    logs = read(path / "controls.json")
    model = pitch.VectorPlant(plan, "C", False)
    for tick in logs:
        t = tick["time_s"]
        if not any(abs(t-target) < 1e-9 for target in (5.75, 6.25, 7.0, 7.5)):
            continue
        i = round(t/dt)
        if i >= len(states):
            continue
        s = states[i]
        snapshots.append(dict(speed=name, dt_s=dt, time_s=t, x_m=s[1], vx_mps=s[4],
                              actual_angle_deg=np.rad2deg(s[19]), commanded_angle_deg=np.rad2deg(tick["desired_angle_rad"]),
                              requested_body_Fx_N=tick["requested_tail_x_N"],
                              actual_body_Fx_N=model.kt[4] * s[18]**2 * np.sin(s[19])))
    return row, snapshots


def plot(rows, out, coarse_dt, limit):
    selected = sorted((r for r in rows if r["dt_s"] == coarse_dt), key=lambda r:r["slowdown_pct"])
    fig, (track, peaks) = plt.subplots(1, 2, figsize=(11,4.7), width_ratios=(1.75,1), layout="constrained")
    colors = ["#666666", "#0072B2", "#008464", "#AB4C1C"]
    styles = [":", "-", "--", "-."]
    for i, (row, color, style) in enumerate(zip(selected, colors, styles, strict=True)):
        s = samples(ROOT / row["source"])
        label = "名义" if row["slowdown_pct"] == 0 else f"慢 {row['slowdown_pct']:g}%"
        track.plot(s[:,0], 100*s[:,1], c=color, ls=style, lw=1.75, label=label)
        peaks.bar(i, row["full_peak_m"]*100, color=color, width=.58)
        peaks.annotate(f"{row['full_peak_m']*100:.2f}", (i, row["full_peak_m"]*100),
                       xytext=(0,5), textcoords="offset points", ha="center", fontsize=9)
    for bound in (-limit,limit):
        track.axhline(100*bound, lw=.9, ls=":", c="#414141")
    peaks.axhline(100*limit, lw=1, ls=":", c="#414141", label="20 cm 门槛")
    peaks.set_xticks(range(len(selected)), [f"{r['slowdown_pct']:g}%" for r in selected])
    peaks.set(xlabel="实际舵机速度降幅", ylabel="全程距起点最远（cm）", title="全程三维偏移")
    peaks.set_ylim(0,1.22*max(limit*100, *(100*r["full_peak_m"] for r in selected)))
    track.set(xlim=(0,12), xlabel="仿真时间（s）", ylabel="前后位置（cm，向前为正）", title="同一控制方案下的实际轨迹")
    track.legend(frameon=False, ncol=2, fontsize=9)
    peaks.legend(frameon=False, fontsize=9)
    for ax in (track,peaks):
        ax.grid(axis="y", alpha=.15)
        ax.set_axisbelow(True)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("20 cm 固定尾杆 · 四种实际舵机速度 · 1 ms 仿真")
    fig.savefig(ROOT/"figures"/(out.name+".png"), dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT/"runs"/spec["study_id"]
    ref = ROOT/spec["reference_run"]
    manifest = read(out/"manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed") or read(out/"plan.json")["experiment"] != spec:
        raise ValueError("Incomplete batch or different protocol")
    control = read(casepath(ref/"nominal", spec["steps_s"][0])/"controller_plan.json")
    old_refinement = read(ref/"refinement.json")
    rows, snapshots, refinement, decisions = [], [], {}, {}
    for name, scale in sorted((spec["new_scales"]|spec["archived_scales"]).items(), key=lambda item:-item[1]):
        archived = name in spec["archived_scales"]
        origin = "archived" if archived else "new"
        stem = (ref if archived else out)/name
        cases = [casepath(stem, dt) for dt in spec["steps_s"]]
        results = []
        for path, dt in zip(cases, spec["steps_s"], strict=True):
            row, records = record_case(path, name, scale, dt, origin, control)
            rows.append(row)
            snapshots.extend(records)
            results.append(row["task_passed"])
        if archived:
            check = old_refinement[name]
        else:
            check = pitch.compare_steps(read(cases[0]/"case_plan.json"), *cases)
            check["same_gates"] = read(cases[0]/"summary.json")["checks"] == read(cases[1]/"summary.json")["checks"]
        refinement[name] = dict(check, origin=origin)
        decisions[name] = bool(all(results) and check["passed"] and check["same_gates"])
    write_table(out/"comparison.csv", rows)
    write_table(out/"phase_snapshots.csv", snapshots)
    write(out/"refinement.json", refinement)
    with plt.rc_context({"font.sans-serif":["Microsoft YaHei","SimHei","DejaVu Sans"], "axes.unicode_minus":False}):
        plot(rows, out, spec["steps_s"][0], control["acceptance"]["max_position_error_m"])
    manifest.update(status="completed", passed_by_speed=decisions,
                    refinement_consistent=all(r["same_gates"] and r["passed"] for r in refinement.values()),
                    analysis_sha256=digest(Path(__file__)))
    write(out/"manifest.json", manifest)


if __name__ == "__main__":
    main()
