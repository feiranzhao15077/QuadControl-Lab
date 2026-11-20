"""Plot tested reversal durations and a recorded pair of position histories."""
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from pitch_reversal_speed import ROOT, RUN, SPEC, case_path, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Batch has not completed step refinement")
    spec = read(SPEC)
    screen = {p:{float(d):m for d,m in rows.items()} for p,rows in read(RUN/"screen.json").items()}
    durations = sorted(screen["fixed"], reverse=True)
    differing = [d for d in durations if screen["fixed"][d]["passed"] != screen["demand"][d]["passed"]]
    common_fail = [d for d in durations if not screen["fixed"][d]["passed"]]
    focus = (differing or common_fail or [durations[-1]])[0]
    baseline_plan = read(case_path(spec, "fixed", spec["baseline_duration_s"], .001)/"case_plan.json")
    limit = baseline_plan["acceptance"]["max_position_error_m"]*100
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (sweep, history) = plt.subplots(1, 2, figsize=(11, 4.4), constrained_layout=True)
    rows = []
    for policy, label, color, style, marker in [
            ("fixed", "固定 2.777 N", "#0072B2", "--", "o"),
            ("demand", "按需 2–4 N", "#AE4512", "-", "s")]:
        points = [screen[policy][d] for d in durations]
        sweep.scatter(durations, [m["position_error_m"]*100 for m in points],
                      label=label, color=color, marker=marker, s=45, zorder=3)
        sample = np.load(case_path(spec, policy, focus, .001)/"trajectory.npz")["samples"]
        pos = sample[:,1:4] - [0.,0.,baseline_plan["task"]["altitude_m"]]
        history.plot(sample[:,0], np.linalg.norm(pos, axis=1)*100, color=color, ls=style, label=label, lw=2)
        for d, m in zip(durations, points):
            event = m["crossing"] or {}
            summary = read(case_path(spec, policy, d, .001)/"summary.json")
            if not summary["completed"]:
                sweep.annotate(f'{summary["duration_s"]:g} s 终止', (d,m["position_error_m"]*100),
                               xytext=(-7,0), textcoords="offset points", va="center", ha="right", fontsize=8)
            rows.append(dict(policy=policy, reversal_s=d, passed=m["passed"],
                duration_s=summary["duration_s"], stop_reason=summary["abort_reason"],
                peak_reference_pitch_rate_deg_s=37.5/d,
                max_position_cm=100*m["position_error_m"], max_attitude_deg=m["attitude_error_deg"],
                energy_J=m["energy_J"], peak_power_W=m["peak_power_W"],
                tail_impulse_Ns=m["tail_impulse_pitch_window_Ns"],
                first_position_failure_s=m["first_position_failure_s"], peak_position_time_s=m["peak_error_time_s"],
                cross_angle_deg=event.get("angle_deg"), cross_hinge_rate_deg_s=event.get("hinge_rate_deg_s"),
                cross_tail_speed_rad_s=event.get("tail_speed_rad_s"), cross_requested_x_N=event.get("requested_x_N"),
                cross_actual_x_N=event.get("delivered_x_N"), failed_gates=",".join(m["failed_gates"])))
    with (RUN/"comparison.csv").open("w", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for ax in (sweep, history):
        ax.axhline(limit, label=f"位置上限 {limit:g} cm", color="#575757", ls=":", lw=1.3)
        ax.set_ylim(bottom=0)
        ax.set_ylabel("距原位的距离（cm）")
        ax.grid(axis="y", alpha=.22)
        ax.spines[["top","right"]].set_visible(False)
    sweep.set_yscale("symlog", linthresh=limit)
    top = max(row["max_position_cm"] for row in rows)*1.18
    ticks = [v for v in [0,10,20,50,100,200,300] if v < top]
    sweep.set_yticks(ticks, [str(v) for v in ticks])
    sweep.set_ylim(0,top)
    sweep.set_title("各档位实际记录的最大偏移")
    sweep.set_ylabel("最大位置偏移（cm，20 cm 以上为对数刻度）")
    sweep.set_xticks(durations, [f"{d:g}" for d in durations])
    sweep.invert_xaxis()
    sweep.set_xlabel("从 +10° 到 −10° 的指令用时（s）")
    sweep.legend(loc="upper left", fontsize=9)
    history.set_title(f"{focus:g} 秒换向的两条飞行轨迹")
    history.legend(loc="upper left", fontsize=8)
    history.axvspan(4, 4+focus, color="#7496a6", alpha=.15, zorder=0)
    history.set_xlim(0, baseline_plan["task"]["end_s"])
    history.set_xlabel("仿真时间（s），阴影为换向时段")
    fig.suptitle("慢舵机原地俯仰  |  Python 闭环仿真，1 ms 物理步长")
    for ext in ["pdf","png"]:
        fig.savefig(ROOT/f"figures/pitch_reversal_speed.{ext}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
