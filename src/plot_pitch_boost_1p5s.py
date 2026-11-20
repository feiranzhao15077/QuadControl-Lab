"""Plot the recorded position and body-x force error of the two faster flights."""
import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_reserve import summarize
from pitch_boost_1p5s import ROOT, RUN, SPEC, casepath, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Study has not passed the step check")
    spec = read(SPEC)
    start, stop = spec["central_reversal_s"]
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","Noto Sans CJK SC","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (position, force) = plt.subplots(2, 1, figsize=(8.3,5.5), layout="constrained")
    for name,label,color,style in [("short","1 秒居中增推","#A84A18","-"),("long","6.2 秒长平台","#0072B2","--")]:
        path = casepath(RUN/name, .001)
        metrics,(t,pos,thrust,angle) = summarize(path)
        rows = [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]
        clock = np.array([r["time_s"] for r in rows])
        idx = np.rint(clock/metrics["physics_dt_s"]).astype(int)
        wanted = np.array([r["requested_tail_x_N"] for r in rows])
        actual = thrust[idx]*np.sin(np.deg2rad(angle[idx]))
        position.plot(t,pos*100, label=label, color=color, ls=style, lw=2)
        force.plot(clock,wanted-actual, color=color, ls=style, lw=2)
    plan = read(casepath(RUN/"short",.001)/"case_plan.json")
    limit = 100*plan["acceptance"]["max_position_error_m"]
    position.axhline(limit,color="#555",ls=":",label=f"位置上限 {limit:g} cm",lw=1.4)
    position.set(xlim=(0,plan["task"]["end_s"]),ylim=(0,None),ylabel="距原位的距离（cm）",xlabel="全程仿真时间（s）")
    position.legend(loc="upper right", fontsize=9)
    force.axhline(0,color="#666",lw=.8,zorder=-1)
    force.set(xlim=(start-.7,stop+1.1),ylabel="所需减实际前后力（N）",xlabel="换向附近的仿真时间（s）")
    for ax in [position,force]:
        ax.axvspan(start,stop,color="#718F9D",alpha=.13,zorder=-2)
        ax.grid(axis="y",alpha=.2)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("慢舵机 1.5 秒俯仰换向  |  阴影为换向指令时段，1 ms 仿真轨迹")
    for ext in ["png","pdf"]:
        fig.savefig(ROOT/f"figures/pitch_boost_1p5s.{ext}",dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
