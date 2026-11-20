"""Plot the saved equal-mean preview comparison without running a flight."""
import matplotlib.pyplot as plt
import numpy as np

from pitch_preview_matched import ROOT, RUN, SPEC, casepath, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Incomplete flight batch")
    new = casepath(RUN/"fixed_matched", .001)
    old = casepath(ROOT/read(SPEC)["reference"], .001)
    plot_pair(new, old, "相同平均提前量下的原地俯仰换向（1 ms 仿真）", "pitch_preview_matched")


def plot_pair(new, old, title, basename):
    plan = read(new/"case_plan.json")
    start, end = plan["preview"]["central_reversal_s"]
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    fig, (horizon, position) = plt.subplots(2, 1, figsize=(8.4,5.6), layout="constrained")
    for path, label, color, style in [(new, "固定提前 169.5 ms", "#0072B2", "--"),
                                      (old, "按尾桨角度差调整", "#A34512", "-")]:
        ticks = [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]
        horizon.step([r["time_s"] for r in ticks], [r["tail_angle_preview_s"]*1000 for r in ticks],
                     where="post", color=color, ls=style, lw=1.8, label=label)
        with np.load(path/"trajectory.npz") as data:
            states = data["samples"]
        origin = [0., 0., plan["task"]["altitude_m"]]
        distance = 100*np.linalg.norm(states[:,1:4]-origin, axis=1)
        position.plot(states[:,0], distance, color=color, ls=style, lw=1.8)
        i = np.argmax(distance)
        position.plot(states[i,0], distance[i], "o", color=color, ms=4)
    horizon.set(xlim=(start-.5, end+.5), ylabel="指令提前量（ms）", xlabel="换向附近的仿真时间（s）")
    horizon.legend(frameon=False, loc="upper right", fontsize=9)
    limit = 100*plan["acceptance"]["max_position_error_m"]
    position.axhline(limit, color="#555", ls=":", lw=1.2, label=f"位置上限 {limit:g} cm")
    position.set(xlim=(0,plan["task"]["end_s"]), ylim=(0,None), ylabel="距原位的距离（cm）", xlabel="全程仿真时间（s）")
    position.legend(frameon=False, loc="upper right", fontsize=9)
    for ax in (horizon, position):
        ax.axvspan(start, end, color="#647C85", alpha=.12, zorder=-1)
        ax.grid(axis="y", alpha=.2)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle(title)
    for ext in ("png", "pdf"):
        fig.savefig(ROOT/f"figures/{basename}.{ext}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
