# 验证体系矩阵（Verification Matrix）

> **状态: DELIVERED（待负责人审核）**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 5 — 系统级验证准备与架构收敛**
> 基线: `HEAD` = `ccfe947` + `3f353a8`
> 依据: [`../validation_plan.md`](../validation_plan.md) · [`../architecture.md`](../architecture.md) §5.1 ·
> [`phase3b3c_decisions.md`](phase3b3c_decisions.md)（D-053/D-054）· [`phase4b6_verification.md`](phase4b6_verification.md)（D-061）·
> [`phase5_architecture_audit.md`](phase5_architecture_audit.md)
>
> **本文件的唯一目的**：把"我们已经证明了什么"与"我们没有证明什么"**分开写清楚**，
> 使任何结论的引用者都能一眼看到其**边界**。**禁止扩大结论。**

---

## 0. 一句话结论

> **本项目当前证明了**：接口**一致**、符号**正确**、时序**正确**、链路**闭合**，
> 且在**列举的工况**上行为**符合冻结设计**。
>
> **本项目当前没有证明**：**Lyapunov 稳定**、**全局吸引域**、**抗扰性能**、
> **噪声鲁棒性**、**真实飞行性能**。

---

## 1. 测试总量（可复现）

```
pytest -q                      → 652 passed
pytest -m unit --collect-only  → 518
pytest -m physics --collect-only → 134
pytest -m regression --collect-only → 0
```

| 目录 | 文件 | `def test_` | 收集数（含参数化） | 标记 |
|---|---|---|---|---|
| `tests/unit/` | 10 | 426 | **518** | `unit` |
| `tests/physics/` | 5 | 131 | **134** | `physics` |
| `tests/regression/` | **0**（仅 `.gitkeep`） | 0 | **0** | `regression` |
| **合计** | 15 | 557 | **652** | |

**逐文件收集数**

| 文件 | 收集 | 主要对象 |
|---|---|---|
| `unit/test_control_params.py` | 117 | 参数体系（`control.*` 键集/分类/量纲/V15） |
| `unit/test_params_loader.py` | 73 | 装载器 V1…V15、SEP-1…4、哈希 |
| `unit/test_attitude_controller.py` | 59 | 姿态环数学与契约 |
| `unit/test_position_controller.py` | 58 | 外环（高度/位置）数学与契约 |
| `unit/test_baseline_config.py` | 43 | 基线冻结（推导重算 + 哈希 + 标注） |
| `unit/test_rate_controller.py` | 43 | 速率环数学、门、限幅、顺序 |
| `unit/test_controller_pipeline.py` | 39 | 编排边界（顺序/dt/反馈路由） |
| `unit/test_motor.py` | 32 | 电机/桨模型 |
| `unit/test_state.py` | 28 | 13 维状态与派生量 |
| `unit/test_quaternion.py` | 26 | 四元数/旋转工具 |
| `physics/test_mixer_allocation.py` | 49 | 分配几何、SA-3、互逆 |
| `physics/test_outer_loop_closed_loop.py` | 28 | **全链路闭环**（Phase 4-6） |
| `physics/test_rigid_body_dynamics.py` | 24 | 刚体动力学不变量 |
| `physics/test_closed_loop_attitude.py` | 20 | **内环闭环**（Phase 3B-3c） |
| `physics/test_attitude_invariants.py` | 13 | 姿态表示不变量 |

---

## 2. 验证矩阵（按"验证对象"组织）

> **覆盖**列写的是**已经断言且通过**的内容；**未覆盖**列写的是**该对象上没有被断言**的内容。
> 空着的"未覆盖"格表示该对象的主要风险已被覆盖。

### 2.1 L1 物理内核

| 验证对象 | 测试 | 覆盖 | 未覆盖 |
|---|---|---|---|
| 四元素代数 | `unit/test_quaternion.py` | Hamilton 积、共轭、最短路径、模长、旋转矩阵往返 | 极端姿态下的浮点极限行为 |
| 13 维状态 | `unit/test_state.py` | 向量↔对象往返、派生量（`v_b`/`ω_w`/`altitude_m`）、归一化与漂移、非法输入拒绝 | 无 |
| 刚体动力学 | `physics/test_rigid_body_dynamics.py` | Newton-Euler 各项、陀螺耦合、自由落体、悬停平衡、对称性 | **气动阻力/风扰**（无模型） |
| 电机 / 桨 | `unit/test_motor.py` | 推力/反扭矩、`kQ/kT` 符号、显式限幅、悬停解 | **一阶滞后**（CF-9 冻结为 0） |
| 控制分配 | `physics/test_mixer_allocation.py` | X 几何派生、解析逆、SA-3 缩放、互逆往返、`AllocationFailure` 契约 | **分配最优性**；**饱和工况级闭环**（`P3B3C-O-2`） |

### 2.2 L3 控制器（数学契约）

| 验证对象 | 测试 | 覆盖 | 未覆盖 |
|---|---|---|---|
| 姿态环 | `unit/test_attitude_controller.py` | 误差定义（90°/180° 定点）、最短路径、倾斜**方向保持**限幅、偏航逐分量限幅、**无积分/无 D 项**、`AttitudeCommand` 无 `Wrench` | 大角**闭环**机动 |
| 速率环 | `unit/test_rate_controller.py` | 误差符号、`ξ(k)`→输出 / `ξ(k+1)`→存储**顺序**、门真值、**冻结不清零**、限幅上报、调用顺序、推力透传 | 非理想角加速度测量（`ω̇` 差分噪声） |
| 外环（高度/位置） | `unit/test_position_controller.py` | 两控制器定义式、量纲、`ξ` 派生、**方向保持**水平限幅、倾角约束、退化规则、两控制器**限制关系**、积分时序、`reset` 行为、与管道集成 | **两环互斥**的编排强制（未实现） |
| 编排边界 | `unit/test_controller_pipeline.py` | 顺序、`step` 生命周期、`dt` 校验、状态只读、反馈路由、**端到端双延迟恒等式** | 无 |
| 契约对象 | `unit/test_control_params.py` | 冻结字段集、`AttitudeCommand` 无 `Wrench`、`ki` 派生、派生量不落盘、V15、能力界 | 无 |

### 2.3 闭环（链路闭合）

| 验证对象 | 测试 | 覆盖 | 未覆盖 |
|---|---|---|---|
| **内环闭环** | `physics/test_closed_loop_attitude.py` | 姿态误差单调衰减、符号链、混控↔电机往返、四元数健康、失败步积分位相等、失败不修需求、确定性 | 大角工况、执行机构动态 |
| **全链路闭环** | `physics/test_outer_loop_closed_loop.py` | 高度单轴释放（收敛、趋势、纯单轴、积分时序、条件积分）、水平恢复（单轴、方向、反向）、倾角约束（不超界 + 恰好触界 + `1/cos`）、推力限制（饱和记录 + 不额外冻结 + 无隐式清零）、零推力退化（偏航保持 + 标志）、**链路恒等式**（`T` 透传 / 分配回显 / 力矩复合一致）、确定性 | **整链抗饱和**（外环看不到内层饱和）；**分配失败下的闭环行为**（`P3B3C-O-2`）；**大角机动** |

### 2.4 参数与配置

| 验证对象 | 测试 | 覆盖 | 未覆盖 |
|---|---|---|---|
| 装载器 | `unit/test_params_loader.py` | V1…V15、SEP-1…4、未知键拒绝、`null` 规则、哈希确定性、来源标注 | 无 |
| 基线冻结 | `unit/test_baseline_config.py` | 文档推导**代码重算**、四项目标精确命中、哈希记录、`simulation baseline` 标注、注入路径一致 | **真实车辆**辨识（未做，需实测） |
| 参数体系 | `unit/test_control_params.py` | 冻结键集、CH/DV/ST 分类、量纲、派生量不落盘、硬编码字面量守卫 | 无 |

---

## 3. **已证明**（可与"已验证条目"同等引用）

> 每条都是**可执行证据**（`pytest` 可复现），且**仅在此范围内**成立。

| 类别 | 具体命题 | 锚定 |
|---|---|---|
| **接口一致** | `AttitudeCommand` / `OuterLoopCommand` / `AllocationFeedback` / `Wrench` 字段集与冻结裁决逐项一致；`T_cmd` 由外环到 `Wrench` **数值透传** | D-041 / D-034 / D-056 / RC-8 |
| | 内环与文档冻结公式一一对应；`AltitudeCommand` 无 `Wrench` 字段 | AT-* / D-042 |
| | 两个外环控制器在"水平参考 = 当前水平状态"时输出**相等**（限制关系） | `P4-CP-2` |
| **符号正确** | 姿态误差取最短路径；`e_att = 2·vec(q_e)`；速率误差 `ω_ref − ω_b` | AT-E3 / RC-E1 |
| | 竖直通道"从下方起始必须向上"；水平指令指向目标；远离目标时指令反向 | `P4-AL` / `P4-PO` |
| | 推力方向与力向量一致（`R·ẑ_b = b`）；倾角约束不超界 | `P4-AT-1` / `P4-FV4` |
| **时序正确** | 速率环 `ξ(k)` 用、`ξ(k+1)` 存（无一步超前） | **CL-6** |
| | 外环同规则；积分增量按**外环周期**、每周期**一次** | `P4-C-6` / `P4-IW1` |
| | 管道内外**双延迟恒等式**；`dt` 不符即**响亮失败** | D-052 / D-035 |
| | 时间只来自周期序号，无墙钟 | `forbid_wall_clock` |
| **链路闭合** | 全链路（外环→…→状态）可运行；两次运行**逐位相同** | D-061 |
| | 分配器自述力矩 == 由旋翼力独立复合的力矩 | S-42 |
| | 分配失败**被记录且不修复**、执行力矩取零、积分冻结而非清零 | AS-4 / NF-1 / FB-4 / RC-AW4 |
| **参数自洽** | 基线八项物理量自洽（悬停转速/TWR/ρ_TQ/悬停指令精确命中） | CF-15 |
| | 外环参数可装载、单位/量纲闭合、能力界 V15 成立 | D-060 |

---

## 4. **未证明**（**禁止**被引用为已成立）

| 未证明 | 含义 | 若需要它，必须先做什么 |
|---|---|---|
| **Lyapunov 稳定** | **未构造任何 Lyapunov 函数**；"轨迹收敛"是**证据**不是**证明** | 建立闭环模型 + 构造候选函数 + 证明导数负定 |
| **全局吸引域** | **未声明**任何吸引域；未做参数空间扫描 | 区域分析或大规模蒙特卡洛（Phase 6） |
| **抗扰性能** | 无风扰、无模型失配、无质量/惯量摄动 | 引入 `simulation/environment` 扰动源（Phase 6） |
| **噪声鲁棒性** | 状态反馈**理想**（A-12）；无传感器噪声、无估计器 | Phase 5/6 的估计器与噪声注入 |
| **真实飞行性能** | 被控对象是**仿真基线**（准静态电机、无阻力、`ω_min=0`）；**无任何数值经过测量** | 实测辨识 + 误差界 ⇒ **新的独立基准**（新 `baseline_id` / 新哈希） |
| **大角机动** | 仅单元级钉住 180° 取值；**闭环大角未测** | 工况表（Phase 6） |
| **执行机构动态** | 一阶时间常数**冻结为 0**（CF-9） | 取消该假设需重推模型 |
| **分配最优性** | 只验证"分配↔电机往返"与矩臂一致，**不涉及最优性** | 独立研究 |
| **整链抗饱和** | 外环**看不到**内层饱和（`P4-2-O-1`）；失败外环不可见 | 新增跨层信号（需 ADR） |
| **冻结点之外的确定性** | 只验证了**同输入逐位相同**；未验证跨平台/跨版本可复现 | CI 与浮点策略（`O-10`） |
| **位置环性能** | 收敛缓慢（3 m 阶跃约 30 s 伴小振荡）——**已记录，未改善**（禁止调参） | 参数重设计（须走 ADR） |
| **偏航权限** | 悬停附近**实际不可执行**（`0.196 N·m` vs 限幅 `5.0 N·m`） | 参数/限幅设计（`P4-6-O-1`） |

---

## 5. 覆盖缺口（按阶段归属）

| 缺口 | 归属 | 编号 |
|---|---|---|
| 回归基线（golden data） | Phase 6 | `P3B3D-O-3` / `O-7` |
| 饱和 + 分配失败的**工况级**闭环 | Phase 6 | `P3B3C-O-2` |
| 正式积分器（`simulation/integrator`） | Phase 6 | **D-054①** |
| 实验层指标 / 场景库 / 蒙特卡洛 | Phase 6 | `P3B3C-O-4` |
| 扰动与噪声注入（`simulation/environment`） | Phase 6 | 本阶段**未建立基础**（见 §7） |
| 估计器与噪声鲁棒性 | Phase 5（原路线图）/ 后续 | `P5-O-*` 未涉 |
| 验证条目**正式编号** | 待分配 | `P3A-O-5` / `P3B1-O-8` / `P3B2-O-7` |
| CI 门禁 | Phase 6 前 | `O-10` |

---

## 6. 测试结构整理（Phase 5 任务 4）

> **只整理，不新增算法；不删除任何有效测试。**

### 6.1 命名一致性 —— 结论：**已一致，无需改动**

15 个测试文件全部为 `test_<被测模块>.py`，函数名为
`test_<行为>__<条件>__<期望>`（双下划线分段），与 `pyproject.toml` 的
`--strict-markers --strict-config` 配合。**未发现命名混乱。**

### 6.2 重复 fixture / helper —— 发现 6 份重复

**发现的重复**：tests 中"**用 AST 去掉 docstring 后扫描可执行源码**"这一辅助逻辑
被**独立实现 6 次**（详见 `phase5_architecture_audit.md` §6.3）：
`test_attitude_controller.py` · `test_controller_pipeline.py` · `test_rate_controller.py` ·
`test_position_controller.py` · `test_closed_loop_attitude.py`（**内联两处**）·
`test_control_params.py`（变体）。

**为何必须去 docstring**：这些检查断言"控制器不 import `ParamLoader` / 不用欧拉角"，
而模块 docstring **恰恰会写**"no ParamLoader"来解释该禁令——纯文本扫描会被**自己的文档**打挂。
（此假阳性在本项目**实际发生过两次**，已在 Phase 4-5 与 4-6 记录。）

**整理方案（本阶段实施）**：抽出**单一实现**到 `tests/source_scan.py`，
提供 `executable_source(path)`（AST 去 docstring + `unparse`）等最小 API，
各测试文件改为导入。**行为不变、断言不变、测试数量不变**。

> **不做的整理**：不合并测试文件、不改测试名、不移动标记、**不删除任何测试**。

### 6.3 验证边界清晰度 —— 已通过文档化解决

原先"每个闭环测试文件各自用 docstring 说明范围"（D-053 / D-061），
**互不可见**。本文件把范围**集中**为 §3 / §4 两张表，各测试文件保留其局部说明。

---

## 7. 关于"为扰动/噪声/真实性扩展建立基础"

Phase 5 任务 4 要求"为后续**扰动/噪声/真实性**扩展建立基础"。
**本节诚实说明本阶段实际建立了什么、没建立什么。**

**已建立（本阶段）**：

| 基础 | 位置 |
|---|---|
| 架构边界**可审计**：每条依赖结论都有 AST 检查支撑 | `phase5_architecture_audit.md` §3 |
| 缺口**已编号、已归类**，不会丢失 | 本文件 §4/§5、`phase5_open_items.md` |
| **外环也纳入闭环**：扰动将来可从"参考/状态/推力"三处注入而不必改控制律 | `experiments/outer_loop_verification.py` |
| 验证层**可注入**：`max_thrust_N` / `dt_*` / `params` 全部构造期注入，便于工况扫描 | 同上 |
| 每个闭环结论**带范围声明**，扩展时不会误把旧结论当基线 | 本文件 §3/§4 |

**未建立（明确记录）**：

* **没有**扰动注入接口（`simulation/environment` 仍为空，Phase 6）；
* **没有**噪声模型或估计器（A-12 假设状态理想）；
* **没有**参数摄动/蒙特卡洛框架；
* **没有**指标计算与回归基线。

⇒ 本阶段交付的是**审计与整理**，**不是**扰动/噪声基础设施。**该基础设施仍属 Phase 6。**

---

## 8. 合规声明

| 项 | 状态 |
|---|---|
| 不修改已有控制律 | ✅ |
| 不改变 `ControllerPipeline` / `AllocationFeedback` / `OuterLoopCommand` / `Wrench` | ✅ |
| 不增加 MPC / LQR / 调参 / EKF / planner / 电机动力学 / 气动 | ✅ |
| 不为改善曲线改参数 | ✅ `configs/**` 未修改 |
| 不删除已有有效测试 | ✅ 测试数与断言**均未减少** |
| **不扩大结论** | ✅ §3 与 §4 **分表**，且 §4 明列"禁止被引用为已成立" |
