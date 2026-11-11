"""Selection and report only from archived optimization/replay records."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT, read, write


def select(out):
    rows=[];chosen={}
    for v in "ABC":
        valid=[]
        for seed in [0,1]:
            folder=ROOT/f"runs/offline_pitch_{v}{seed}_{read(ROOT/'configs/offline_pitch_plan.json')['formal_batch_suffix']}"
            manifest=read(folder/"manifest.json")
            assert manifest["status"] in ["completed","failed"]
            if (folder/"result.json").exists():
                row=read(folder/"result.json")
                row.update(path=str(folder.relative_to(ROOT)),objective=read(folder/"candidate.json")["objective"])
                if row["validated_candidate"]:valid.append(row)
            else:row=dict(vehicle=v,seed=seed,path=str(folder.relative_to(ROOT)),validated_candidate=False,program_error=True)
            rows.append(row)
        chosen[v]=min(valid,key=lambda r:r["objective"])["path"] if valid else None
    write(out/"selection.json",dict(rows=rows,chosen=chosen,rule="minimum declared objective among independently validated candidates, within each vehicle only"))
    print(json.dumps(dict(chosen=chosen,validated=sum(r["validated_candidate"] for r in rows)),ensure_ascii=False))


def report(out):
    selection=read(ROOT/"runs/offline_pitch_selection_v1/selection.json")
    halves={}
    for v,path in selection["chosen"].items():
        if path:
            halves[v]=read(ROOT/f"runs/offline_pitch_{v}_half_v1/result.json")
    rows=selection["rows"]
    validated=[r for r in rows if r["validated_candidate"]]
    accepted={}
    for v,h in halves.items():
        d=h["difference"]
        accepted[v]=bool(h["same_pass_classification"] and h["summary"]["passed"] and
            d["position_m"]<=.04 and d["attitude_deg"]<=.4 and d["body_rate_radps"]<=.15 and
            h["summary"]["power_governor_steps"]==0 and h["summary"]["driver_clipped_steps"]==0)
    metrics=dict(validated_candidates=len(validated),refinement=halves,refinement_accepted=accepted,
        all_three_fixed_task_pass=all(accepted.get(v,False) for v in "ABC"),selection=selection)
    write(out/"derived_metrics.json",metrics)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
    baseline=[read(ROOT/f"runs/focused_pitch_middle_v1/focused_pitch_middle_{v}/summary.json")["motion_max_rate_error_radps"] for v in "ABC"]
    xx=np.arange(3)
    axs[0].bar(xx-.18,baseline,width=.36,color="#777777",label="Previous feedback controller")
    for i,v in enumerate("ABC"):
        p=selection["chosen"][v]
        if p:
            s=read(ROOT/p/"replay/summary.json")
            axs[0].bar(i+.18,s["motion_max_rate_error_radps"],width=.36,color="#0072B2",label="Validated offline replay" if i==0 else None)
        else:axs[0].text(i+.18,.1,"No validated\ncandidate",ha="center",fontsize=8,rotation=90)
    axs[0].axhline(1.5,color="#D55E00",ls="--",label="Original task limit")
    axs[0].set(xticks=xx,xticklabels=["A: original","B: tail off","C: tail enabled"],ylabel="Max body-rate tracking error (rad/s)",title="Same 0.87 s task / full recovery required",ylim=(0,None))
    axs[0].legend(fontsize=8)
    p=selection["chosen"]["C"]
    if p:
        a=np.load(ROOT/p/"replay/tail_physics.npz")["samples"]
        mask=(a[:,0]>=2.15)&(a[:,0]<=3.8)
        axs[1].plot(a[mask,0]-2.5,a[mask,2],color="#0072B2")
        axs[1].set_ylim(0,max(.05,float(a[mask,2].max())*1.1))
        axs[1].set_title(f"Selected C replay / peak {a[:,2].max():.4g} N")
    else:axs[1].text(.5,.5,"No independently validated C candidate",transform=axs[1].transAxes,ha="center")
    axs[1].axvline(0,color="#777777",ls=":")
    axs[1].axvline(.87,color="#777777",ls=":")
    axs[1].set(xlabel="Time relative to pitch motion start (s)",ylabel="Actual model tail thrust (N)")
    for ax in axs:ax.grid(axis="y",alpha=.2);ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("Offline pitch feasibility / actual original-Python-plant replay data\nKnown-model open-loop sequences; not realtime feedback or hardware verification",fontsize=11)
    fig.savefig(ROOT/"figures/offline_pitch.png",dpi=170);fig.savefig(ROOT/"figures/offline_pitch.pdf");plt.close(fig)
    report_rows=[]
    for r in rows:
        if r.get("program_error"):
            report_rows.append(f"| {r['vehicle']} | {r['seed']} | 程序失败 | — | — | — | 否 |");continue
        report_rows.append(f"| {r['vehicle']} | {r['seed']} | {r['return_status']} | {r['motion_max_tracking_error_deg']:.5f} | {r['motion_max_rate_error_radps']:.5f} | {r['tail_peak_N']:.5g} | {'是' if r['validated_candidate'] else '否'} |")
    decision=("A/B/C在同一0.87s任务下都找到了经原模型与步长检查的离线可行序列。旧B/C失败不能视为该任务的物理能力上限；但B也通过，因此不能把改善归功于第五旋翼，也没有证明更快动作的净收益。" if metrics["all_three_fixed_task_pass"] else "本轮仅对通过独立重放与步长检查的候选确认离线可行性；没有通过的组仍是证据不足，不能由局部求解失败判定物理无解。")
    text=f"""# 离线俯仰控制：完整时域优化与独立重放

2026-11-11 · Python仿真 · 固定0.87s动作 · 非实时、非实物

{decision}

## 问题定义与公平性

保留0→+60°→−60°→0，三段旋转180/270/180ms，中间各120ms停留。完整任务15.37s。0–2.2s沿用已有驱动，B/C共用B的准备轨迹且尾桨为零；2.2–15.37s直接优化每10ms的电机驱动，包含尾桨预转和全部恢复。2.5s时的机体状态必须接近共同准备目标（位置/速度各0.02m或m/s、姿态0.5°、角速度0.02rad/s）；这是额外研究约束，不是用户硬件要求。

模型沿用各组质量、重心、惯量、主/尾30/90ms响应、固定180°尾向、4N尾上限、20N主驱动上限和每1ms平均模型电输入300W。所有硬件数值仍是既有仿真参数或研究假设。优化器使用略严格的数值余量，最终验收继续用原阈值。

本轮替换的是控制序列生成方式。旧合推力请求Mg·max(R33,0)和控制器内部限幅没有被误当作物理定律；三组获得相同推力规划自由度。因此任何改善可能来自未来动作规划和合推力策略的共同变化，不能仅归因于预测时域变长。

## 实现与前置验证

Python3.11研究环境新增固定CasADi3.7.2（未改变自主项目环境），使用IPOPT直接多重射击。预测模型按原1ms解析电机、中点气动力/角动量/电能和四元数归一化RK4构造，保留全三维刚体耦合。A/B为17状态、C为18状态。没有重建显示物理或引入示意动画。

三组历史固定驱动的完整预测重放，位置差小于6e-10m、电能差小于6e-12J；解析雅可比与中心差分误差小于1e-9，后补二阶导数误差小于9e-9。独立调用原仿真组件重放B，验收分类及各关键标量一致。首个preflight在构造矩阵不等式时因CasADi接口语义失败；改为逐元素约束后，v2通过。

第一项A0数值先导（v1）在180s CPU上限结束，准备约束及完整重放失败，保留全部候选；未继续B/C。改用精确Hessian与自适应障碍参数后的v2在底层libcasadi.dll访问冲突0xc0000005后退出，没有候选轨迹。之后仅在独立环境升级CasADi至3.8.2、关闭可选简单边界转换，并以v3重做物理一致性、一/二阶导数及原机门槛。未确认底层故障的更细根因，不把软件失败当作物理不可行证据。各修正均在下一批结果之前记录在计划中，旧源码、失败目录和系统日志摘录保留。

六项初值求解：每组原轨迹初值及一次确定性执行器扰动初值。相同目标、最大迭代数和CPU预算；没有强制尾桨使用或给尾桨使用奖励。驱动正则项按可用电机数取均值，综合目标只用于组内候选选择，不作为跨构型能力指标。完整计划见`configs/offline_pitch_plan.json`。

## 全部候选

| 组别 | 初值 | 求解器状态 | 重放最大姿态误差 ° | 重放最大角速度误差 rad/s | 尾推力峰值 N | 验证可行 |
|---|---:|---|---:|---:|---:|---|
{chr(10).join(report_rows)}

“验证可行”要求原任务全部通过、准备阶段守约、预测与原模型重放一致，并且物理后备功率保护器/驱动裁限没有介入。求解器的最优性终止状态单独列出；达到时间上限不等于物理失败，求解器返回成功也不自动等于动作成功。全部控制指令、状态、功率、尾推力、迭代进展和失败信息均已存档。

每组从验证可行候选中按声明目标选一个，再保持10ms控制序列不变作0.5ms独立重放。详见`runs/offline_pitch_report_v1/derived_metrics.json`；通过计数不能解释为飞行成功概率。

![实际Python重放：原控制器与离线候选在同一0.87s动作的角速度误差，以及选中C的尾推力。全部初值与失败仍在上表。](../figures/offline_pitch.png)

## 结论限制

{decision}

离线序列利用了已知模型和未来动作，不处理状态扰动后的实时重规划。没有检验实时NMPC、模型不确定性、传感器误差、尾桨动态转向或折叠伸缩。有限初值没有全局最优保证；没有更短时长试验，所以不能据本轮声明扩展机动极限。

## 复现入口

`src/offline_pitch_model.py`只提供优化预测；`src/offline_pitch_run.py`调用现有QuadControl组件做独立重放。原开发工作树及旧仓库未修改。每个批次带源码ZIP、条件和状态。前置检查在`offline_pitch_preflight_v1/v2`，六项求解在`offline_pitch_A0_v1`至`C1_v1`，选中候选在`offline_pitch_selection_v1`，步长诊断在`offline_pitch_A/B/C_half_v1`（仅存在被选中的组）。
"""
    (ROOT/"docs/offline_pitch_report.md").write_text(text,encoding="utf-8")
    files=[ROOT/"configs/offline_pitch_plan.json",ROOT/"src/offline_pitch_model.py",ROOT/"src/offline_pitch_run.py",Path(__file__)]
    batch=ROOT/"runs/focused_pitch_middle_v1"
    files += [batch/"protocol.json",batch/"quad_params.yaml"]
    for v in "ABC":
        folder=batch/f"focused_pitch_middle_{v}"
        files += [folder/p for p in ["conditions.json","summary.json","physics.npz","midpoint_physics.npz","actuator_physics.npz"]]
    write(out/"provenance.json",dict(hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},simulation_only=True))
    print(json.dumps({k:v for k,v in metrics.items() if k not in ["selection","refinement"]},ensure_ascii=False))


if __name__=="__main__":
    ap=argparse.ArgumentParser();ap.add_argument("stage",choices=["select","report"]);args=ap.parse_args()
    out=ROOT/f"runs/offline_pitch_{'selection' if args.stage=='select' else 'report'}_v1";out.mkdir(exist_ok=False)
    (select if args.stage=="select" else report)(out)
