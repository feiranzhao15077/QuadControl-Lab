"""Render stored closed-loop flights at matched delivered tail impulse."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from analyze_pitch_reserve import summarize
from pitch_equal_impulse import ROOT, RUN, SPEC, casepath, read


def main():
    if not read(RUN/"manifest.json").get("verified"):
        raise ValueError("Comparison has not passed the impulse and trajectory checks")
    spec = read(SPEC)
    fixed = casepath(RUN/"fixed_slow", .001)
    demand = casepath(ROOT/spec["reference"], .001)
    calibration = read(RUN/"calibration.json")
    plan = read(fixed/"case_plan.json")
    start, stop = plan["pitch_study"]["pitch_window_s"]
    limit_cm = 100 * plan["acceptance"]["max_position_error_m"]
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (position, thrust) = plt.subplots(2, 1, sharex=True, figsize=(8.8, 5.4), layout="constrained")
    fixed_label = f'固定 {calibration["plateau_N"]:.3f} N 平台'
    for path, label, color, style in [(fixed, fixed_label, "#0072B2", "--"),
                                      (demand, "按需分配 2–4 N", "#B94912", "-")]:
        _, (time, error, delivered, _) = summarize(path)
        position.plot(time, error*100, color=color, ls=style, lw=2, label=label)
        thrust.plot(time, delivered, color=color, ls=style, lw=2)
    position.axhline(limit_cm, color="#505050", ls=":", lw=1.5, label=f"位置容差 {limit_cm:g} cm")
    position.legend(loc="upper left", ncol=3, fontsize=9)
    for ax in (position, thrust):
        ax.axvspan(start, stop, color="#53768c", alpha=.09, zorder=-1)
        ax.grid(axis="y", color="#d9dcde", lw=.6)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_ylim(bottom=0)
    position.set_ylabel("距原位的距离（cm）")
    thrust.set_ylabel("实际尾推力（N）")
    thrust.set_xlabel("仿真时间（s）")
    thrust.set_xlim(0, plan["task"]["end_s"])
    fig.suptitle(f'慢舵机原地俯仰 ±10°  |  阴影动作段的尾推力冲量均为 {calibration["target_Ns"]:.3f} N·s')
    for ext in ("png", "pdf"):
        fig.savefig(ROOT/f"figures/pitch_equal_impulse.{ext}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
