"""Plot measured displacement and hinge angle for the preview comparison."""
import matplotlib.pyplot as plt

from analyze_pitch_reserve import summarize
from pitch_angle_preview import ROOT, RUN, SPEC, casepath, read


def main():
    if read(RUN/"manifest.json")["status"] != "completed":
        raise ValueError("Batch incomplete")
    spec = read(SPEC)
    start,end = spec["central_reversal_s"]
    plan = read(casepath(RUN/"zero",.001)/"case_plan.json")
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","Noto Sans CJK SC","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,(position,hinge) = plt.subplots(2,1,figsize=(8.5,5.5),layout="constrained")
    for name,label,color,style in [("zero","原分配器","#444444",":"),("fixed","固定提前量","#0072B2","--"),
                                   ("gap","按角度差调整提前量","#AD4818","-")]:
        _,(t,pos,_,angle) = summarize(casepath(RUN/name,.001))
        position.plot(t,pos*100,label=label,color=color,ls=style,lw=2)
        hinge.plot(t,angle,color=color,ls=style,lw=2)
    limit = 100*plan["acceptance"]["max_position_error_m"]
    position.axhline(limit,label=f"位置上限 {limit:g} cm",color="#666",ls="-.",lw=1)
    position.set(xlim=(0,plan["task"]["end_s"]),ylim=(0,None),ylabel="距原位的距离（cm）",xlabel="全程仿真时间（s）")
    position.legend(loc="upper right",fontsize=8,ncol=2)
    hinge.set(xlim=(start-.5,end+1.0),ylabel="实际尾桨转角（°）",xlabel="换向附近的仿真时间（s）")
    for ax in [position,hinge]:
        ax.axvspan(start,end,color="#7995A0",alpha=.14,zorder=-2)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.2)
    fig.suptitle("1.5 秒原地俯仰换向  |  4 N 长平台，1 ms 仿真轨迹")
    for ext in ["png","pdf"]:
        fig.savefig(ROOT/f"figures/pitch_angle_preview.{ext}",dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
