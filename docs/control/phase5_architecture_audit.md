# Phase 5 架构一致性审计（Architecture Conformance Audit）

> **状态: DELIVERED（待负责人审核）**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 5 — 系统级验证准备与架构收敛**
> 审计基线: `HEAD` = `ccfe947`（Phase 4-6）+ `3f353a8`（几何缺陷修复）
> 审计方法: **对真实源码做 AST 结构检查**，不是阅读文档后的印象；每条结论给出**可复现的检查**。
> 依据: [`../architecture.md`](../architecture.md) §3（分层）§4（关系）§5（数据流）§9（ADR）·
> [`../parameter_management.md`](../parameter_management.md) §6 ·
> [`../control/attitude_controller_design.md`](attitude_controller_design.md)（**AT-3 / AT-4b / AT-41**）·
> [`../control/phase3b1_decisions.md`](phase3b1_decisions.md)（**D-038**）·
> [`../control/phase4_parameter_assembly_design.md`](phase4_parameter_assembly_design.md)（**P4-B-1**、§7.2）
>
> **本阶段不增加任何控制算法，不修改任何控制律。**

---

## 1. 当前控制链完整图

```
                         期望轨迹（参考）
         PositionReference / AltitudeReference
                              │
                              ▼
        ┌─────────────────────────────────────────────────┐
        │  L3  controllers/position                       │
        │  PositionController（水平 2 轴 + 共享竖直通道）    │
        │  AltitudeController（仅竖直，同一共享通道）         │
        │  输出：OuterLoopCommand{AttitudeReference, T_cmd} │
        └────────────────────────┬────────────────────────┘
                                 │  采样保持（外环慢于内环）
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L3  controllers/pipeline                       │
        │  ControllerPipeline.step（编排，无状态、无控制律）  │
        └────────────────────────┬────────────────────────┘
                                 │  AttitudeReference + T_cmd
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L3  controllers/attitude                       │
        │  AttitudeController（P + 倾斜/偏航限幅，无积分）    │
        │  输出：AttitudeCommand{ω_ref, α_ref}             │
        └────────────────────────┬────────────────────────┘
                                 │
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L3  controllers/rate                           │
        │  RateController（PID + FF + 限幅 + 陀螺项）        │
        │  输出：Wrench{total_thrust_N, torque_body_Nm}     │
        └────────────────────────┬────────────────────────┘
                                 │  AllocationFeedback（**上一步**，只回此环）
                                 │
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L2  core/mixer                                 │
        │  allocate（SA-3 缩放 / AllocationFailure）        │
        │  输出：n = ω²                                    │
        └────────────────────────┬────────────────────────┘
                                 │
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L2  core/motor                                 │
        │  rotor_forces（推力 / 反扭矩 / 显式限幅）           │
        └────────────────────────┬────────────────────────┘
                                 │  T_total, τ_body
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L1  core/dynamics                              │
        │  state_derivative（Newton-Euler，含陀螺耦合）      │
        └────────────────────────┬────────────────────────┘
                                 │  ẋ
                                 ▼
        ┌─────────────────────────────────────────────────┐
        │  L1  core/state                                 │
        │  QuadState（13 维，归一化 / 校验 / 派生量）         │
        └────────────────────────┬────────────────────────┘
                                 │  反馈
                                 └──────► 回到最外环（下一周期）

        闭环补全（**仅验证层**，L5）：
          experiments/closed_loop_verification.py   内环闭环（Phase 3B-3c）
          experiments/outer_loop_verification.py    全链路闭环（Phase 4-6）
                                                     ↑ 复用上者的验收用 RK4
```

> **外环 → 管道的连接方式**：由 `P4-O-5` 的隐含裁决（"新增外层编排、不扩展管道"）确定为
> **采样保持适配器**，位于**管道之外**（`phase4_parameter_assembly_design.md` §7.4）。

---

## 2. 分层职责表（输入 / 输出 / 状态 / 参数来源 / 禁止依赖）

| 层 / 模块 | 输入 | 输出 | 持有的状态 | 参数来源 | **禁止依赖** |
|---|---|---|---|---|---|
| **`core/params`**（L0+） | YAML 文件 | 类型化 `QuadParams` / `SimulationParams` | 无（纯函数式装载） | **文件（唯一允许者，A7）** | 不 import 上层 |
| **`core/state`**（L1） | 13 维向量 | `QuadState` + 派生量 | 无 | 无 | 无控制/积分/噪声 |
| **`core/dynamics`**（L1） | `QuadState`, `T`, `τ` | `StateDerivative` | 无 | 注入的物理量 | 不决定推力如何产生 |
| **`core/motor`**（L2） | `n = ω²` | `RotorForces` | 无 | 注入 | 不做分配、不做姿态解算 |
| **`core/mixer`**（L2） | `Wrench` | `AllocationResult` \| `AllocationFailure` | 无 | 注入的几何/kT/kQ | 不做控制补偿（**D-033**） |
| **`controllers/attitude`**（L3） | `QuadState`, `AttitudeReference`, `AttitudeControlParams` | `AttitudeCommand` | 饱和标志 + 步计数（**无积分**） | **注入** | **不读文件 · 不依赖 `ParamLoader` · 不 import `core.dynamics`**（D-038 / AT-3） |
| **`controllers/rate`**（L3） | `ω_b`, `AttitudeCommand`, `T_cmd`, `AllocationFeedback?`, 惯量 | `Wrench` | **积分 `ξ`（唯一）+ `ω_prev` + 门 + 分配器回声** | **注入** | 同上 |
| **`controllers/position`**（L3） | `QuadState`, `PositionReference` / `AltitudeReference`, 注入配置 | `OuterLoopCommand` | `ξ_z` / `ξ_xy` / 步计数 / 标志 | **注入** | 同上 + **不消费 `AllocationFeedback`** + **不 import `core.motor`/`core.mixer`**（P4-B-1） |
| **`controllers/pipeline`**（L3） | 上述两组控制器 + `dt_control_s` | `ControlStep` | **仅步计数器** | 注入 | 不分配、不积分、不推进时间 |
| **`controllers/reference`**（契约） | — | 全部冻结对象 | 无 | — | 不 import 装载器（仅 `TYPE_CHECKING` 引 `core.mixer`） |
| **`experiments/`**（L5） | `QuadParams` + 初态 + 参考 | 日志 | 物理状态 + 健康计数 | 注入 | **不被任何生产层 import**（A5） |
| **`simulation/`**（L4） | — | — | — | — | **本阶段仍为空**（Phase 6） |

---

## 3. 重点检查项（逐条给出可复现证据）

审计脚本对 `controllers/**/*.py` 做 AST 解析：取**实际 import 语句**，
并用"**去掉 docstring 的可执行源码**"做名称/调用扫描（避免 docstring 里的
"no ParamLoader" 之类**反向**触发）。

### 3.1 控制器层：是否读文件 / 依赖 `ParamLoader` / 依赖 `core.dynamics`

| 检查 | 结果 |
|---|---|
| 任何 `controllers/**` 出现 `open(` 调用 | **0** ✅ |
| 任何 `controllers/**` 出现 `ParamLoader` 名称 | **0** ✅ |
| 任何 `controllers/**` import `core.dynamics` | **0** ✅ |
| 任何 `controllers/**` import `core.motor` | **0** ✅ |
| 任何 `controllers/**` import `core.params` | ⚠️ **2 处**（见 §6 发现 A） |

**证据（实际 import 集合）**：

| 模块 | import |
|---|---|
| `attitude/controller.py` | `controllers.reference`, **`core.params`** ⚠️, `dataclasses`, `enum`, `numpy` |
| `rate/controller.py` | `controllers.rate.config`, `controllers.reference`, `core.mixer`, **`core.params`** ⚠️, `dataclasses`, `enum`, `numpy` |
| `position/altitude.py` | `controllers.position.{channels,orientation}`, `controllers.reference`, `core.state`, `numpy` |
| `position/controller.py` | 同上 |
| `position/channels.py` | `dataclasses`, `numpy` |
| `position/orientation.py` | `numpy` |
| `pipeline.py` | `controllers.{attitude,rate,reference}`, `core.mixer`, `core.state`, `dataclasses`, `numpy` |
| `reference.py` | `core.mixer`（**仅 `TYPE_CHECKING`**）, `dataclasses`, `enum`, `numpy`, `typing` |

> **`core.mixer` 出现在 `pipeline.py` / `rate/controller.py` / `reference.py` 是否越界？**
> **否**。三处都只需 `Wrench`（分配器的**输入**契约）与 `AllocationFeedback`（**接口对象**），
> 不调用 `allocate`，也不接触可行域几何。`allocate` 的**唯一**调用者是 `experiments/`（验证层）
> 与将来的编排层——**分层方向正确**。

### 3.2 外环：是否消费 `AllocationFeedback` / 是否旁路 `ControllerPipeline`

| 检查 | 结果 |
|---|---|
| `controllers/position/**` 可执行源码中出现 `AllocationFeedback` | **0** ✅（仅在 docstring 中**解释其缺席**） |
| `controllers/position/**` 的 `update` 是否有 `feedback` 参数 | **无** ✅ |
| `controllers/position/**` 是否 import `ControllerPipeline` | **0** ✅（外环**不**旁路也不驱动管道） |

**谁引用 `ControllerPipeline`（可执行源码）**：仅 `controllers/__init__.py`（包导出）
与 `experiments/closed_loop_verification.py`（验证层）。
⇒ **外环位于管道之外，由编排层（尚未实现）按采样保持适配**——与 `P4-O-5` 一致。

### 3.3 内环：积分状态唯一性

| 对象 | 积分状态 | 通道数 |
|---|---|---|
| `controllers/rate/controller.py` | `_integral`（**唯一**） | 1（三轴向量，单位 rad） |
| `controllers/position/channels.py` | `_xi`（竖直） | 1（标量，单位 m·s） |
| `controllers/position/controller.py` | `_xi_horizontal` + 组合的竖直通道 | 1（水平向量）+ 复用竖直 |

**结论：积分状态按"环 + 通道"唯一，无重复累积。** 每个物理误差只被**一个**积分器累积：

| 物理量 | 唯一的积分器 |
|---|---|
| 角速率误差 | `RateController._integral` |
| 竖直位置误差 | `VerticalChannel._xi` |
| 水平位置误差 | `PositionController._xi_horizontal` |

**注意（设计约束，非缺陷）**：`PositionController` 与 `AltitudeController` **各自持有**竖直积分。
二者**互斥使用**（同时运行会让两个控制器同时决定 `T_cmd`，违反 `P4-T-1` 的唯一所有者）。
**当前没有编排层强制该互斥**——属**尚未实现**（`P4-2-O-5`），不是既存违反。

---

## 4. 其它结构检查

| 检查 | 结果 |
|---|---|
| 生产层（`core`/`controllers`/`simulation`）是否 import `experiments/`（规则 A5） | **0 违反** ✅ |
| `experiments/` 是否 import 下层 | 是（A5 **允许**）✅ |
| `core/**` 是否 import `controllers`/`experiments`（A2 反向依赖） | **0** ✅ |
| 冻结接口字段是否与记录一致 | ✅ 见 §5 |

---

## 5. 冻结接口签名核对（与 D-034 / D-041 / D-056 / D-060 逐字段一致）

| 对象 | 实际字段（AST 提取） | 冻结依据 | 一致 |
|---|---|---|---|
| `AllocationFeedback` | `allocation_ok: bool` · `alpha: float` · `requested_wrench` · `achieved_wrench: object \| None` · `failure_reason: str \| None` · `step_index: int` | **D-034**（6 字段最小集） | ✅ |
| `AttitudeCommand` | `omega_ref_body_radps` · `alpha_ref_body_radps2`（可选） | **D-041**（**无** `Wrench` 字段） | ✅ |
| `AttitudeReference` | `q_ref_wb` · `omega_ref_ff_body_radps?` · `alpha_ref_body_radps2?` | D-041 / AT-I4 | ✅ |
| `PositionReference` | `position_ref_world_m` · `yaw_ref_rad` · `velocity_ref_world_mps?` · `acceleration_ref_world_mps2?` | **D-056** `P4-I-1` | ✅ |
| `AltitudeReference` | `altitude_ref_m` · **`yaw_ref_rad`** · `climb_rate_ref_mps?` · `acceleration_ref_mps2?` | **D-056 `P4-I-2` + D-060（补 `yaw_ref_rad`）** | ✅ |
| `OuterLoopCommand` | `attitude_reference` · `total_thrust_N` | **D-056** `P4-I-3` | ✅ |
| `Wrench` | `total_thrust_N` · `torque_body_Nm` | D-022 / F3 | ✅ |

> `AltitudeReference.yaw_ref_rad` 原在 D-056 表**漏列**，经 `P4-2-O-8` 裁决、`P4-3-O-2` 登记，
> 在 Phase 4-4 由 **D-060** 补入文档并实现。**本条已闭合**，此处作为一致性核对记录。

---

## 6. 审计发现

> 按负责人 Phase 5 任务 6 的规则分类：**A = 控制律错误**、**B = 架构违反冻结**、
> **C = 数学公式错误** ⇒ **停止并报告，不直接修改**；其余（文档过期 / 命名不一致 /
> 测试说明缺失）⇒ 可修复。

### 6.1 发现 A（**类别 B：架构违反冻结**）——控制器 import `core.params`

> ✅ **已在 Phase 5-1 修复并关闭（`P5-O-1` Closed after patch）。**
> 修法：两处 import 移入 `if TYPE_CHECKING:` 守卫（两模块均已
> `from __future__ import annotations`，**零行为变化**）。
> 实测：`controllers/**` 运行期 `core.params` import **由 2 处降为 0 处**；
> 两个参数类型在运行期**不再存在于模块命名空间**，类型提示保留（`mypy` 通过）。
> **下述内容是修复前的审计记录，保留以说明问题为何成立。**
>
> **一处如实说明**：修复后导入控制器**仍会**间接加载 `core.params`，
> 路径 `controllers/rate` → `core.mixer` → `core/mixer/geometry.py` → `core.params`。
> 那是 **L2 对参数对象 `QuadParams` 的合法向下依赖**（A1 允许），
> **不是**控制器层依赖，且 `core/**` 不在本轮授权内。
> 因此"控制器层契约违反"**已消除**，而更强的"导入控制器即不见 `core.params`"
> **未达成且不在授权范围**。

**事实**：`controllers/attitude/controller.py:53` 与 `controllers/rate/controller.py:59`
各有一处**模块级**（非 `TYPE_CHECKING`）import：

```
from core.params import AttitudeControlParams
from core.params import RateControlParams
```

**违反的冻结条款**（两条，措辞明确）：

* **D-038 / AT-3 / AT-41**：`controllers/**` **不得** `import core.params` 的装载入口；
  配置须以**注入对象**到达。
* **`phase3b1_decisions.md` §"控制器不依赖 `ParamLoader`"**：
  "`controllers/**` **不得** `import core.params`"，并称
  "控制器连'参数对象'都不持有 ⇒ A7 的约束被**更强**地满足"。

**可复现证据**：

```
$ python -c "import controllers.attitude.controller, sys; \
             print([m for m in sys.modules if m.startswith('core.params')])"
['core.params', 'core.params.loader', 'core.params.schema']
```

`core/params/__init__.py` **急切**导入 `ParamLoader`
（`from core.params.loader import ParamLoader`），因此**任何**对 `core.params` 的导入
——包括 `from core.params.schema import X`——都会**传递性加载 `core.params.loader`**。

**严重度评估（诚实标注，避免夸大）**：

| 维度 | 实测 |
|---|---|
| import 期是否发生文件 I/O | **否**（`builtins.open` 插桩：`file opens = NONE`） |
| `ParamLoader` 是否可从控制器模块取到 | **否**（`hasattr(ctrl, "ParamLoader") == False`） |
| `loader` 模块是否被加载进 `sys.modules` | **是** |
| 是否可据此读文件 | 否（无引用路径），但**契约边界已被跨越** |

⇒ 这是**结构性契约违反**（import 边界 + 传递性模块加载），**不是**已发生的功能泄漏。
它使"控制器不依赖装载器"这条冻结约束**只能靠约定维持，不能靠 import 结构维持**。

**为何我认为它是真实违反而非过度解读**：被违反的条款是
"`controllers/**` 不得 `import core.params`"——**字面禁止**，且**未区分** `TYPE_CHECKING`
与运行期。当前实现是运行期 import。

**建议修法（**未实施**，待裁决）**：两条独立路径
1. 把两处 import 移入 `if TYPE_CHECKING:` 块。因两个模块均 `from __future__ import annotations`，
   注解是惰性字符串，**运行期完全不需要**该名称 ⇒ 改动极小、零行为变化。
2. 更彻底：让 `core/params/__init__.py` **不要急切**导入 `ParamLoader`
   （改为惰性导出），使"只取类型"不再拖入装载器。此法同时修好**所有**消费者。

**登记为 `P5-O-1`。** ~~按任务 6 规则，本阶段停止并报告，不直接修改。~~
> ✅ **Phase 5-1 已修复并关闭**：`Closed after patch`（见 §6.1 顶部说明）。

### 6.2 发现 B（**类别：文档过期**，已修复）——README 严重滞后

`README.md` 声明"当前阶段：Phase 2.6…**288 项测试**"，实际为 Phase 5 且 **652 项**；
技术路线图中 Phase 3/4/5 仍标"建议排期"，而三者**均已完成**；
仓库结构注释称 `configs/quad_params.yaml` 为"schema 2.1.0，数值待确认"（实为 **2.4.0**、
八项物理量 + 控制组**均已确认**）；`controllers/` 下标注 "Phase 3 / Phase 4" 未反映已实现。

⇒ **已在任务 5 修复**，且**未改动任何技术结论**（详见 `README.md` 差异）。

### 6.3 发现 C（**类别：测试说明缺失 / 重复**，已整理）——AST 源码扫描有 6 份实现

`tests/` 中"去掉 docstring 取可执行源码再扫描"这一辅助逻辑被**重复实现 6 次**：

| 位置 | 形态 |
|---|---|
| `test_attitude_controller.py` | 具名 helper |
| `test_controller_pipeline.py` | 具名 helper |
| `test_rate_controller.py` | 具名 helper |
| `test_position_controller.py` | 具名 helper `_executable_source` |
| `test_closed_loop_attitude.py` | **内联两次**（两处 `ast.parse`/`ast.unparse`） |
| `test_control_params.py` | 变体（只取 float 字面量） |

⇒ 属"命名不一致 / 说明缺失"类，**可整理**。计划见 `verification_matrix.md` §6
（**不删除任何有效测试**）。

### 6.4 发现 D（**类别：目录契约缺口**）——`tests/regression/` 为空但已被声明

`tests/regression/` **只有 `.gitkeep`**，即**0 个测试文件**；而 `pyproject.toml` 已声明
`regression` marker，`docs/architecture.md` §3 目录映射也已登记该层。

⇒ **不是缺陷**（Phase 6 才建立回归基线，`P3B3D-O-3` 已登记），但**README 的测试计数
不应把它算作已覆盖层**。已在此记录，并同步进 `verification_matrix.md` §5。

### 6.5 发现 E（**类别：文档过期**，**未修改**）——`meta.pending_items` 已过时

`configs/quad_params.yaml` 的 `meta.pending_items` 当前内容为：

```yaml
pending_items:
  - control.altitude / control.position (Phase 4 - no frozen design yet)
  - control.limits.max_thrust_N (Phase 4 - collective-thrust bound)
```

但实测当前状态为：

| 组 | 状态 |
|---|---|
| `control.rate` | **已填充**（14 键） |
| `control.attitude` | **已填充**（5 键） |
| `control.altitude` | **已填充**（6 键） |
| `control.position` | **已填充**（4 键） |
| `control.limits.max_thrust_N` | **已填充**（`20.0`） |

⇒ 该字段声称"尚无冻结设计"，而**五组全部已填充并冻结**（D-045…D-051、**D-060**）。

**为何本阶段不修**：修改它将**改变 `configs/quad_params.yaml` 的字节**，
从而**改变其内容哈希**；而哈希被
`tests/unit/test_baseline_config.py::test_baseline_document__records_the_current_config_hash`
与 `docs/reference/baseline_vehicle.md` §4 **联合锁定（SEP-3）**。
那属于**配置变更**，超出 Phase 5 授权的"可能修改：`README.md`"范围。

**无测试因此失败**（已核查：`pending_items` 无任何测试断言），
故不构成阻塞，仅属文档与实际状态不一致。

**登记为 `P5-O-6`（建议在下次触碰该配置时一并更正，并同步哈希与 `baseline_vehicle.md` §4）。**

---

## 7. 审计结论（正面项）

| 结论 | 依据 |
|---|---|
| **控制链闭合且方向正确** | §1 图与 §4 反向依赖检查（0 违反） |
| **控制器无文件 I/O** | §3.1（插桩实测 `open` = 0） |
| **外环不消费 `AllocationFeedback`、不旁路管道** | §3.2 |
| **积分状态按环+通道唯一** | §3.3 |
| **冻结接口字段逐项一致** | §5 |
| **规则 A5 未被违反** | §4（生产层不 import `experiments/`） |
| **唯一行为偏差是 §6.1 的 import 边界** | §6.1（严重度已实测界定） |

---

## 8. 本阶段开放项（`P5-O-*`）

| ID | 事项 | 类别 | 立场 |
|---|---|---|---|
| **`P5-O-1`** | 控制器模块级 import `core.params`（传递性拉入 `ParamLoader`） | **架构违反冻结（B）** | ✅ **Closed after patch**（Phase 5-1，§6.1） |
| `P5-O-2` | 两外环控制器的**互斥**尚无编排层强制 | 未实现（`P4-2-O-5` 同源） | 只登记 |
| `P5-O-3` | `tests/regression/` 为空但已声明 | 目录契约缺口 | 已登记（`P3B3D-O-3` 同源） |
| `P5-O-4` | 6 份重复的 AST 源码扫描 | 测试结构 | 已整理（§6.3） |
| **`P5-O-5`** | Phase 4-1…4-6 六轮裁决未登记进 ADR | 流程/文档 | ✅ **Closed**（Phase 5-1：新增 **D-062** + §10.15） |
| **`P5-O-6`** | `meta.pending_items` 已过时（称"尚无冻结设计"，实际五组全已填充） | 文档过期 | ⏳ **Deferred**（改动会变更配置哈希，超授权范围；§6.5） |

---

## 9. 合规声明

| 项 | 状态 |
|---|---|
| 不修改已有控制律（4 个 controller） | ✅ **未修改** |
| 不改变 `ControllerPipeline` / `AllocationFeedback` / `OuterLoopCommand` / `Wrench` | ✅ **未修改** |
| 不增加 MPC / LQR / 调参 / EKF / planner / 电机动力学 / 气动 | ✅ **未增加** |
| 不为改善曲线改参数 | ✅ `configs/**` **未修改** |
| 发现 A/B/C 类问题**停止并报告** | ✅ §6.1 已报告且**未修改** |

**基线可执行状态**：`pytest` **652 passed** ｜ `ruff` 干净 ｜ `mypy` 47 文件 0 问题。
