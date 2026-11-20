"""Export the measured window outcomes and two full flight histories."""
import csv

import matplotlib.pyplot as plt

from analyze_pitch_reserve import summarize
from pitch_boost_window import ROOT, RUN, SPEC, casepath, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Window experiment incomplete")
    spec = read(SPEC)
    screen = {float(w):m for w,m in read(RUN/"screen.json").items()}
    confirmed = {float(w) for w in read(RUN/"refinement.json")}
    passed = [w for w in screen if screen[w]["passed"]]
    focus = min(passed, key=lambda w:screen[w]["energy_J"]) if passed else max(screen)
    benchmark = casepath(ROOT/spec["passing_reference"], .001)
    low = casepath(ROOT/spec["low_reference"], .001)
    plan = read(benchmark/"case_plan.json")
    start, stop = plan["pitch_study"]["pitch_window_s"]
    edge = plan["reserve"]["transition_s"]
    long_width = stop-start-2*edge
    cap_window = (start+edge, stop-edge)
    center = sum(spec["central_reversal_s"])/2
    reference_J = read(benchmark/"summary.json")["electrical_energy_J"]
    outcomes = [(0.,None,None,low,False), (long_width,*cap_window,benchmark,True)]
    outcomes.extend((w,center-w/2,center+w/2,ROOT/m["source"],False) for w,m in sorted(screen.items()))
    rows = []
    for width,on,off,path,is_benchmark in outcomes:
        m = read(path/"diagnostics.json")
        diff = reference_J-m["energy_J"] if m["passed"] else None
        rows.append(dict(plateau_s=width, command_start_s=on, command_end_s=off, source=m["source"],
            passed=m["passed"], half_step_available=is_benchmark or width == 0 or width in confirmed,
            max_position_cm=100*m["position_error_m"], max_attitude_error_deg=m["attitude_error_deg"],
            electrical_J=m["energy_J"], peak_W=m["peak_power_W"], saving_J=diff,
            saving_percent=100*diff/reference_J if diff is not None else None,
            pitch_window_impulse_Ns=m["tail_impulse_pitch_window_Ns"], failed_gates=",".join(m["failed_gates"])))
    with (RUN/"comparison.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda r:r["plateau_s"]))
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","Noto Sans CJK SC","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (pos, thrust) = plt.subplots(2, 1, figsize=(8.4,5.2), sharex=True, layout="constrained")
    for path,label,color,style in [(benchmark,f"{long_width:g} s 长平台","#0072B2","--"),
                                   (ROOT/screen[focus]["source"],f"{focus:g} s 短平台","#AD4213","-")]:
        _,(t, distance, delivered, _) = summarize(path)
        pos.plot(t, distance*100, label=label, color=color, ls=style, lw=2)
        thrust.plot(t, delivered, color=color, ls=style, lw=2)
    limit = 100*plan["acceptance"]["max_position_error_m"]
    pos.axhline(limit, ls=":", color="#545454", label=f"位置门槛 {limit:g} cm")
    pos.legend(loc="upper left", fontsize=9, ncol=3)
    pos.set_ylabel("距原位的距离（cm）")
    thrust.set_ylabel("实际尾推力（N）")
    thrust.set_xlabel("仿真时间（s），阴影为机身换向时段")
    for ax in [pos,thrust]:
        ax.axvspan(*spec["central_reversal_s"], color="#688898", alpha=.12)
        ax.set_xlim(0,plan["task"]["end_s"])
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", alpha=.2)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("慢舵机 2 秒俯仰换向  |  1 ms 闭环仿真轨迹")
    for ext in ["png","pdf"]:
        fig.savefig(ROOT/f"figures/pitch_boost_window.{ext}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
