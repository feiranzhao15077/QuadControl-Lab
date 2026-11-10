"""Publish archived maneuver coverage and comparisons without altering criteria."""
from pathlib import Path
from analyze_passive import read_json

ROOT=Path(__file__).resolve().parents[1]
rows=read_json(ROOT/"runs/motion_suite_analysis_v1/summary.json")
validation=read_json(ROOT/"runs/motion_suite_analysis_v1/validation.json")
formal=[r for r in rows if not r["id"].endswith("dt_half")]
table=[]
for kind in ["pitch_reversal","roll360"]:
    for level in ["nominal","fast"]:
        for sign in [1,-1]:
            rr=[r for r in formal if (r["kind"],r["level"],r["direction"])==(kind,level,sign)]
            statuses=[]
            for v in "ABC":
                r=next(x for x in rr if x["vehicle"]==v)
                statuses.append("通过" if r["passed"] else "失败："+"、".join(r["failed_checks"]))
            label=("俯仰反转" if kind=="pitch_reversal" else "360°滚转")+("正向" if sign>0 else "反向")
            table.append(f'| {label} | {"常规" if level=="nominal" else "加快"} | {rr[0]["scheduled_motion_s"]:.2f} | '+" | ".join(statuses)+" |")
detail=[]
for r in formal:
    detail.append(f'| {r["id"]} | {r["tracking_deg"]:.3f} | {r["rate_error_radps"]:.3f} | {"—" if r["brake_rate_radps"] is None else format(r["brake_rate_radps"],".4f")} | {r["height_loss_m"]:.3f} | {r["energy_J"]:.2f} | {r["tail_peak_N"]:.6f} |')
passed=sum(r["passed"] for r in formal)
ctail=max(r["tail_peak_N"] for r in formal if r["vehicle"]=="C")
diagnostic=[]
for r in formal:
    if r["level"]=="fast" and r["direction"]==1:
        diagnostic.append(f'| {r["id"]} | {r["action_peak_body_rate_radps"]:.3f} | {r["action_delta_altitude_m"]:.3f} | {r["action_peak_to_later_drop_m"]:.3f} | {r["action_energy_J"]:.2f} |')
failures=[dict(id=r["id"],checks=r["failed_checks"]) for r in rows if not r["passed"]]
steptext="\n".join(f'- {s["id"]}：位置差{s["max_position_difference_m"]:.5f} m，姿态差{s["max_attitude_difference_deg"]:.5f}°，角速度差{s["max_body_rate_difference_radps"]:.5f} rad/s；诊断{"通过" if s["passed"] else "失败"}。' for s in validation["steps"])
report=f'''# 新动作实验：快速俯仰反转制动与左右360°滚转

_2026-11-10启动，2026-11-11完成 · Python动力学、理想状态反馈、固定结构；纯计算研究_

## 实际完成

完成24项事先声明的A/B/C动作对照，另有2项预声明步长减半诊断。24项中{passed}项通过、{24-passed}项失败；这是所选确定性工况的计数，不是成功概率。全部条件、成功/失败、实际主尾转速/推力、电输入与求解记录保存。

本轮C组尾桨的最大实际模型推力为{ctail:.6f} N，上限4 N。在所测固定方向、位置和控制策略下，尚未因辅助推力获得原机完成不了的新动作。若两档均通过，只能说明还未触及动作能力边界。

加快俯仰反转的原机最大姿态误差约2.67°，加装机构两组约2.80–3.00°；加快正向滚转三组约2.32°。加装后的完整任务模型电能约多11%，没有出现可辨别的C优于B的辅助推力收益。

A为原四旋翼；B为携带尾部机构但辅助桨关闭；C为同一机构且允许辅助桨工作。本轮固定已有后20 cm共面质量模型（新增72.7 g），尾桨固定180°、上限4 N、90 ms响应；主桨30 ms、J/效率/300 W共同推进输入模型沿用。这个布置仍受未知机身和主桨净空限制，未认定为可安装结构。

## 两类新动作与难度

俯仰反转：0→正或负60°，停留0.12 s，再反转到另一侧60°，停留0.12 s，返回0°。常规三段旋转分别0.35/0.50/0.35 s，总动作1.44 s；加快为0.20/0.30/0.20 s，总动作0.94 s。两种方向交换先后顺序，用于检查单尾桨方向偏置。

滚转：绕世界x轴连续正/负360°，常规0.90 s，加快0.65 s；没有倒置停留。采用连续四元数和解析角速度/角加速度参考，避免直接切换欧拉角。以相应轴的四元数投影展开核对实际角行程，未把回到正立误认为完成一圈。

各组先沿用1 s悬停、1.5 s上冲参考，再执行动作并恢复12 s；初始8 m。旋转阶段继续使用Mg·max(R33,0)的正向推力请求，倒飞托举策略修正作为后续独立问题。核心刚体方程、RK4、电机/能量模型、反馈增益与分配方法均沿用；新增内容是参考动作与验收。

原机与尾桨组共用10 ms预测、两初值分配、20 N主驱动指令限制、300 W推进电输入预算。相同功率上限不意味着相同实际消耗。

## 事先声明的验收

旋转动作期间，在100 Hz控制时刻要求最大完整姿态跟踪误差≤10°、角速度参考误差范数≤1.5 rad/s；俯仰制动停留的前40 ms作为安定时间，其余区间要求机体角速度范数≤1 rad/s。实际轴向总角行程与请求的差≤20°。这些都是研究默认值，不是用户给定硬件规格。

同时要求动作完成、无触地、高度损失≤5 m，并沿用最后1 s位置≤0.5 m、速度≤0.25 m/s、正立姿态误差≤3°、机体角速度≤0.2 rad/s的恢复标准。滚转没有静止倒置要求，旧倒置停留判据不应用于新动作。

额外给出1 ms物理时刻对连续参考的姿态误差作为诊断；不会看到结果后放宽或改换验收采样标准。动作完成时长由参考预设，因此只能报告两档中哪档通过，不能声称已求得最短完成时间或最大机动包线。

## 分组通过情况

| 动作 | 难度 | 旋转与停留总时长 s | A原机 | B尾桨关 | C允许工作 |
|---|---|---:|---|---|---|
{chr(10).join(table)}

## 全部24项指标

| 工况 | 姿态误差 ° | 角速度误差 rad/s | 停留后段角速度 rad/s | 高度损失 m | 模型电能 J | 尾桨峰值 N |
|---|---:|---:|---:|---:|---:|---:|
{chr(10).join(detail)}

对尾桨作用应同时看C与B、A：C/B相近说明加装结构与控制参考已经能解释大部分表现；C通过本身不证明第五旋翼增加能力。任何加快工况的失败都保留具体原因。制动残余角速度、动作跟踪误差与恢复成功分别报告，避免只看最后回到正立。

观察到各组总高度损失接近后，补充了不参与通过判定的动作阶段诊断：动作期间的累计最高点至后续低点的最大落差、阶段首末高度变化、动作电能、峰值角速度，以及全程最低高度发生时刻。它们直接由1 ms保存数据计算，列于summary.csv/JSON，属于看过初步结果后的诊断，不伪称预先声明的验收。总高度损失可能主要发生在回到8 m目标的恢复阶段，不能直接当作翻转瞬间的掉高。

| 加快正向样例 | 动作峰值角速度 rad/s | 动作首末高度变化 m | 动作峰值至后续低点落差 m | 动作期模型电能 J |
|---|---:|---:|---:|---:|
{chr(10).join(diagnostic)}

动作首末高度变化为正表示期间净上升，源于预先上冲，不表示失重或无重力。阶段电能和完整任务电能意义不同。

提前终止工况的电能与完整任务不可直接比较节能。全部电能都是未校准电机效率与旋翼平方律下的模型推进输入，不能作为电池测量。

![保存的真实Python数据：加快正向俯仰反转和加快正向滚转的实际角行程、参考和高度；全部方向和难度数据另见完整表。](../figures/motion_suite.png)

图只选择两种加快正向动作便于阅读，完整24项表含反向及失败。曲线来自实际仿真数据，没有平滑、补点或动画物理。图中轴向角度用于显示旋转行程；验收仍使用完整四元数距离。

## 必要验证与记录

运行配置的旧allocation_method.unchanged描述继承了“reference/acceptance不变”的文本；本轮新动作和标准由motion、motion_policy及study_scope明确声明，以这些具体条件为准。归档配置保留原样；生成脚本仅为今后使用修正描述，分析目录metadata_clarification.json记录此说明，无须补跑物理。

3项新测试通过：两个轴和正反方向的解析四元数导数、扰动态下世界/机体角速度变换；360°符号和行程；俯仰停留时序及零参考角速度。5项既有基准测试通过。没有新增物理内核。

全部轨迹的时钟、有限状态、实际力矩、电输入/能量、旋翼角动量和实际转速预测独立核对，结果见`runs/motion_suite_analysis_v1/validation.json`。每例抽样3个动作阶段物理步，使用保存输入重放原RK4，避免只验证显示数据。

{steptext}

步长诊断针对整条轨迹，不能解释为硬件不确定性验证。通过/失败分类还应对照两次运行各自的原始判据，不能仅依赖轨迹差大小。

- 配置：`configs/motion_suite.json`，在观察结果前声明24项对照和2项数值诊断。
- 原始记录：`runs/motion_suite_v1`，每例含条件、13维状态、电机/尾桨/功率数据、控制CSV、求解器JSONL、结果、车辆参数；批次含代码ZIP和哈希。
- 汇总：`runs/motion_suite_analysis_v1`，保留全部结果CSV/JSON、验证和来源哈希。
- 源码：独立工作树`experiments/tail_auxiliary/motions.py`及原运行器的可选新动作接口，提交`70b6033`。

复现使用研究venv，在独立工作树运行`python -m experiments.tail_auxiliary.geometry_study --protocol <motion_suite.json绝对路径> --out <不存在的新目录>`。自主穿林工作树未改动。

参考[PX4控制分配分层文档](https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/concept/control_allocation.md)保持动作参考、反馈控制和执行器分配的职责分离；本轮动作数据和结论全部由本项目仿真得到。

## 结论边界与下一步

本轮已经把动作覆盖扩展到俯仰反转制动和左右完整滚转。测试时长只有两档、布置只有一个、传感器/尾流/结构柔性未建模，不能据此认定构型创新性或极限性能。

下一项依据实际差异选择：若两档均过，先缩短动作时间寻找失败边界；若有方向性失败，分析力矩与响应限制；若C与B仍相近，比较能表达额外推力需求的任务目标。三维组合动作涉及多轴参考及控制耦合，在关键控制架构决定前按用户要求提示切换Astra。
'''
(ROOT/"docs/motion_suite_report.md").write_text(report,encoding="utf-8")
from analyze_passive import write_json
write_json(ROOT/"runs/motion_suite_analysis_v1/failures.json",failures)
