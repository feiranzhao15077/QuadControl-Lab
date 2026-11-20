"""Compare measured position, delivered thrust and force error at three timings."""
import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_reserve import summarize
from pitch_boost_timing import ROOT, RUN, SPEC, casepath, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Timing experiment incomplete")
    spec = read(SPEC)
    ref = casepath(ROOT/spec["center_reference"], .001)
    plan = read(ref/"case_plan.json")
    start, stop = spec["reversal_s"]
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (pos, tail, force) = plt.subplots(3, 1, figsize=(8.5, 7.0), layout="constrained")
    for path,label,color,style in [(casepath(RUN/"early",.001),"提前 0.25 秒","#0072B2","--"),
                                    (ref,"居中","#333333",":"),
                                    (casepath(RUN/"late",.001),"推迟 0.25 秒","#B44D17","-")]:
        _,(t,distance,thrust,angle) = summarize(path)
        pos.plot(t,distance*100, color=color, ls=style, lw=1.9, label=label)
        tail.plot(t,thrust, color=color, ls=style, lw=1.9)
        data = [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]
        times = np.array([r["time_s"] for r in data])
        ids = np.rint(times/.001).astype(int)
        requested = np.array([r["requested_tail_x_N"] for r in data])
        residual = requested - thrust[ids]*np.sin(np.deg2rad(angle[ids]))
        force.plot(times,residual, color=color, ls=style, lw=1.8)
    limit = 100*plan["acceptance"]["max_position_error_m"]
    pos.axhline(limit, color="#777", ls="-.", lw=1, label=f"位置上限 {limit:g} cm")
    pos.set_ylabel("距原位的距离（cm）")
    pos.set(xlim=(0,plan["task"]["end_s"]), ylim=(0,None), xlabel="全程仿真时间（s）")
    pos.legend(loc="upper right", fontsize=8, ncol=2)
    tail.set_ylabel("实际尾推力（N）")
    tail.tick_params(labelbottom=False)
    tail.set_xlim(start-.65,stop+.65)
    force.set_ylabel("所需减实际前后力（N）")
    force.set(xlim=tail.get_xlim(), xlabel="换向附近的仿真时间（s）")
    force.axhline(0, lw=.8, color="#666", zorder=-1)
    for ax in (pos,tail,force):
        ax.axvspan(start,stop, color="#819BA7", alpha=.13, zorder=-2)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.2)
    fig.suptitle("1 秒尾推力平台的时机对照  |  阴影为机身换向，1 ms 仿真轨迹")
    for ext in ["png","pdf"]:
        fig.savefig(ROOT/f"figures/pitch_boost_timing.{ext}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
