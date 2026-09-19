# Phase 3B-2 审核裁决记录 (Phase 3B-2 Decision Record)

> **状态: FROZEN (Phase 3B-2 审核通过)**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 3B-2 — Attitude Controller Mathematical Design（审核完成）**
> 基线: `HEAD = 67abea4`（Phase 2.6）+ D-033…D-040
> 上游依据: [`attitude_controller_design.md`](attitude_controller_design.md)（设计冻结稿）·
> [`attitude_control_interface.md`](attitude_control_interface.md)（Phase 3A，本次**被修订**）·
> [`../architecture.md`](../architecture.md) §9（ADR Log）§10.6（Phase 3B-2 裁决同步）·
> [`phase3b1_decisions.md`](phase3b1_decisions.md)（D-038…D-040）
>
> **本文件是 Phase 3B-2 四项裁决的权威记录。** 它**不实现**控制器、**不进入** Phase 3B-3。
> 本次是**首次修订既有冻结文档**（Phase 3A `attitude_control_interface.md`），
> 修订范围与理由见 §3，且**未触动**架构约束。
> 四项裁决登记为 `docs/architecture.md` 的 **D-041 / D-042 / D-043 / D-044**。

---

## 1. 裁决索引

| # | 指令事项 | 冻结对象 | 本文条款 | ADR |
|---|---|---|---|---|
| ① | `AttitudeCommand` 正式定义 | `{omega_ref_body_radps, alpha_ref_body_radps2}` | **P3B2-1** | **D-041** |
| ② | 更新 Phase 3A 文档 | 删除旧 `w_ff: Wrench` 表述；**保持** `controller → wrench → mixer` 架构 | **P3B2-2** | **D-042** |
| ③ | 限幅参数归属 | `max_tilt_rad` 与 `max_yaw_rate` 归属 **`control.attitude`** | **P3B2-3** | **D-043** |
| ④ | 数值与 schema | `control` 参数**暂不填数值**；**schema 暂不升级** | **P3B2-4** | **D-044** |

---

## 2. P3B2-1 — `AttitudeCommand` 正式定义（对应 ADR **D-041**，关闭 `P3B2-O-1`）

### 2.1 裁决文本

姿态环的输出对象**正式定义**为：

```
[公式 AT-I1]   AttitudeCommand{
                   omega_ref_body_radps  : ℝ³,   # rad/s,  Body FLU   （必需）
                   alpha_ref_body_radps2 : ℝ³,   # rad/s², Body FLU   （可选，缺失为 0）
               }
```
* **姿态环输出**：**角速度参考** + **角加速度前馈**。
* **不包含**任何 `Wrench` 字段（无 `total_thrust_N`、无 `torque_body_Nm`）。

### 2.2 字段语义（冻结）

| 字段 | 单位 | 坐标系 | 必需性 | 语义 |
|---|---|---|---|---|
| `omega_ref_body_radps` | rad/s | **b (FLU)** | **必需** | 期望机体角速度（= 限幅后的 P 输出 + 参考角速度前馈），速率环的跟踪目标 |
| `alpha_ref_body_radps2` | rad/s² | **b (FLU)** | 可选（缺失 = 显式零） | 期望机体角加速度，供速率环 FF-2 前馈通道（RC-U5） |

### 2.3 与前序裁决的衔接

| 衔接点 | 说明 |
|---|---|
| **D-033**（前馈在 controller 侧） | ✅ 未变：角速度/角加速度前馈仍在 controller 侧合成，先于分配 |
| **D-036**（姿态环无积分） | ✅ 未变：本对象无语义与积分相关；姿态环不消费 `AllocationFeedback` |
| **D-038**（控制器不读配置） | ✅ 未变：`AttitudeCommand` 是纯数据对象 |
| **D-039**（`enable_rate_ff` / `enable_gyro_ff`） | ✅ 一致：`omega_ref` 是 FF-1 的载体；陀螺前馈仍只在速率环产生 |
| **D-040**（速率环三轴独立） | ✅ 一致：`omega_ref` 三分量逐轴对应 roll/pitch/yaw |

### 2.4 与 `Wrench` 的关系（**架构不变**）

```
controller → wrench → mixer        （D-033，未触动）
   │            │        │
   │            │        └─ core/mixer.allocate（纯分配，禁控制补偿）
   │            └─ Wrench（T, τ）：由 controllers/rate 产生
   └─ AttitudeCommand（ω_ref, α_ref）：由 controllers/attitude 产生
```
**"controller → wrench → mixer" 仍是唯一的前馈/补偿位置约束**：
被删除的只是"姿态环可以**直接**产出 `w_ff: Wrench`"这一条**接口表述**。

---

## 3. P3B2-2 — Phase 3A 文档修订（对应 ADR **D-042**）

### 3.1 修订范围（**唯一一次对既有冻结文档的修改**）

修订文件：`docs/control/attitude_control_interface.md`（Phase 3A，原状态 FROZEN v1.0.0）。

| 位置 | 修订内容 | 目的 |
|---|---|---|
| 标题块 | 增加"Phase 3B-2 修订记录"提示（版本 → `1.1.0`） | 可追溯 |
| **AC-9b（新增）** | 正式定义 `AttitudeCommand{omega_ref_body_radps, alpha_ref_body_radps2}` | 落实 P3B2-1 |
| **AC-10 第 3 条** | **删除**"姿态环可以直接产出前馈 `w_ff`（例如悬停推力前馈 `m·g`）"；改为"`Wrench` 的产生链固定为 `controller → wrench → mixer`；姿态环只输出角速度参考/角加速度前馈" | 删除旧表述 |
| 输出对象表 | `controllers/attitude` 行：`w_ff（可选，Wrench）` → `alpha_ref_body_radps2（可选，缺失为 0）` | 消除 `Wrench` 字段 |
| **AC-11** | 增加"两层前馈的分工"说明（速率环陀螺前馈 / 姿态环角加速度前馈） | 保持架构约束的可读性 |
| §3.4 接口草案 | `-> AttitudeCommand` 注释与 `feedback` 注释更新（标注本环不消费反馈，AT-36） | 一致性 |

### 3.2 **未改动**的内容（重要）

| 未改动 | 说明 |
|---|---|
| **`controller → wrench → mixer`** | ✅ 架构约束**原样保留**（D-033 / AC-11 主体不变） |
| AC-10 第 1、2 条 | ✅ `Wrench` 的物理量要求、禁自算混控矩阵，均不变 |
| **AC-7（误差四元数定义）** | ✅ 逐字不变（Phase 3B-2 完全沿用，并在 `AT-7` 补充了"为什么不能写反"的论证） |
| AC-12…AC-22（分配接口 / anti-windup） | ✅ 不变（D-034）；仅 AC-16/AC-19 的适用范围仍按 D-036 生效 |
| AC-35…AC-39（参数归属判据） | ✅ 判据不变；仅 §9.2/§9.3 的**提议键**按下文 P3B2-3 迁移 |
| `core/`、`configs/`、`controllers/` | ✅ 零改动 |

### 3.3 修订纪律（本项目首次修订冻结文档，记录规则）

1. **必须**有负责人明文指令（本次为"更新 Phase 3A 文档：删除旧 `w_ff: Wrench` 表述"）；
2. **必须**在文档内留下修订痕迹（新增条款 + 说明删除原因），**禁止**静默改写冻结条文；
3. **必须**同步 ADR（D-042）与设计文档（`AT-32` 改为"已裁决确认"）；
4. **不得**借修订之机改动未获指令的条文（本次未动 AC-7/AC-11 主体/AC-12…AC-22）。

---

## 4. P3B2-3 — 限幅参数归属 `control.attitude`（对应 ADR **D-043**，关闭 `P3B2-O-2`）

### 4.1 裁决文本

1. **`max_tilt_rad` 与 `max_yaw_rate` 归属 `control.attitude`**。
2. `max_tilt_rad` **自 `control.limits` 迁入** `control.attitude`；
   `max_yaw_rate` 为 **`control.attitude` 新增键**。
3. `control.limits` 仅保留 `max_thrust_N`（属外环/分配器域）。

### 4.2 冻结的键表（含命名口径）

| 键（**冻结**） | 单位 | 来源 | 说明 |
|---|---|---|---|
| `control.attitude.kp_att_roll` | 1/s | 新增（Phase 3B-2 设计） | 滚转姿态比例增益 |
| `control.attitude.kp_att_pitch` | 1/s | 新增 | 俯仰姿态比例增益 |
| `control.attitude.kp_att_yaw` | 1/s | 新增 | 偏航姿态比例增益 |
| `control.attitude.max_tilt_rad` | rad | **自 `control.limits` 迁入** | 倾斜误差上限 |
| `control.attitude.max_yaw_rate_radps` | rad/s | **新增** | 偏航角速度命令上限 |

> **命名说明（`P3B2-O-9`）**：`max_yaw_rate` 的键名**带单位后缀**为
> **`max_yaw_rate_radps`**，以遵守 `parameter_management.md` §4.1 的
> "单位后缀写入键名"纪律（`max_tilt_rad` 原键名已含 `_rad`，沿用）。
> 若负责人坚持无后缀名，须显式豁免该纪律（记为开放项 `P3B2-O-9`）。
>
> **`e_sin_max_xy` 不落盘**：它是 `max_tilt_rad` 的**派生量**
> `e_sin_max_xy = 2·sin(max_tilt_rad/2)`（`AT-C4a`），由控制器在**注入配置时**换算
> ——符合"派生量不存储"纪律（`parameter_management.md` §6）。
> 该裁决同时消除了"两个数据源需一致性校验"的风险。

### 4.3 边界与后果

| 项 | 结论 |
|---|---|
| 分组形状 | ⚠️ **组内键发生迁移/新增**；`ControlParams` 的**分组形状不变**（仍 `rate`/`attitude`/`altitude`/`position`/`limits`），故 **D-037 的口径未被破坏** |
| `control.limits` | 迁移后仅含 `max_thrust_N`；`max_tilt_rad` 键**移出**（不再在 `limits` 中保留副本） |
| 归属理由 | 两个限幅都是**姿态环内部的命令整形约束**（倾斜误差上限、偏航速率上限），由姿态环施加，故归姿态环分组；`max_thrust_N` 作用于推力通路，不属本环 |
| 与 D-040 口径 | ✅ 一致：姿态环参数同样**三轴独立**（三个 `kp_att_*`）；限幅为**几何/速率约束**（非增益），按物理语义设键 |
| 落盘时机 | **本次不落盘**（见 P3B2-4）；迁移与新增在 Phase 3B-3 与填值**一并**执行 |
| `schema_version` | 迁移 + 新增键属**破坏性键变更** ⇒ 必须在 Phase 3B-3 提升 `meta.schema_version`（当前 `"2.2.0"`）并补 ADR |

### 4.4 与 Phase 3A 提议键的关系

`attitude_control_interface.md` §9.2/§9.3 的提议键现状：

| Phase 3A 提议 | 现状 |
|---|---|
| `control.limits.max_tilt_rad` | **迁入** `control.attitude.max_tilt_rad` |
| `control.limits.max_thrust_N` | 保留，**不属本环** |
| `control.attitude.kp_att`（单键，1/s） | **被三轴键取代**（D-040 口径 + 本设计 §9.1） |
| `control.attitude.kd_att`（无量纲） | **取消**（`AT-21`：本环无 D 项，阻尼由速率环承担） |
| （无） | **新增** `control.attitude.max_yaw_rate_radps` |

---

## 5. P3B2-4 — 数值与 schema 暂不变更（对应 ADR **D-044**）

### 5.1 裁决文本

1. **`control` 参数暂不填数值**：`rate` / `attitude` / `altitude` / `position` /
   `limits` 全部继续为 `null`。
2. **schema 暂不升级**：`configs/quad_params.yaml` 的 `meta.schema_version` **保持 `"2.2.0"`**，
   `meta.status` 保持 `"confirmed"`，`meta.pending_items` **保持现状**。
3. 因此本次**不改动任何 YAML 文件**；P3B2-3 的键迁移/新增**只在文档中冻结**。

### 5.2 后果与理由

| 项 | 说明 |
|---|---|
| V1 行为 | `null` 为硬错误 ⇒ 装载器继续**正确拒绝**闭环运行。这是**有意的阻塞**：没有增益就没有闭环结论 |
| 为什么迁移与填值**一并**做 | 仅迁移/新增键位而不赋值的中间态没有独立价值，且会造成**两次** `schema_version` 提升（`2.2.0 → 2.3.0 → 2.4.0`）。D-044 要求**一次**变更完成"迁移 + 新增 + 填值 + 版本提升 + ADR" |
| 与 `P3B1-O-4` 的关系 | 速率环填值（`P3B1-O-4`）与本裁决是**同一件事**，Phase 3B-3 统一处理 |
| 阻塞影响 | Phase 3B-3 **不能**在任何闭环实验前跳过该步骤；这在进入 3B-3 时是**首要任务** |

### 5.3 Phase 3B-3 的参数变更清单（**本次不执行**，仅登记）

| # | 变更 | 类型 |
|---|---|---|
| 1 | `control.rate` 14 键（D-040 / D-039） | 新增 + 填值 |
| 2 | `control.attitude.kp_att_{roll,pitch,yaw}` | 新增 + 填值 |
| 3 | `control.attitude.max_tilt_rad`（自 `control.limits` 迁入） | 迁移 + 填值 |
| 4 | `control.attitude.max_yaw_rate_radps` | 新增 + 填值 |
| 5 | `control.limits.max_tilt_rad` | **删除**（已迁出） |
| 6 | `control.limits.max_thrust_N` | 填值（Phase 4 才被消费） |
| 7 | `meta.schema_version` → 提升（如 `"3.0.0"`，破坏性键变更） | 版本 |
| 8 | `meta.pending_items` / `meta.confirmed_*` / 新增 ADR | 元信息 |
| 9 | `bool` 键承载方式（`Mapping[str, float]` 放不下 `enable_*_ff`） | 类型（`P3B1-O-4`） |

---

## 6. 一致性核对（本次同步自检）

| 检查项 | 结果 |
|---|---|
| 改动 `core/**` | ❌ 未改动 |
| 改动 `configs/*.yaml` | ❌ 未改动（`control.*` 仍 `null`；两文件哈希不变） |
| 产生控制代码（`controllers/**/*.py`） | ❌ 仍为 **0** |
| 实现 PID / anti-windup / 仿真实验 | ❌ 无 |
| 进入 Phase 3B-3 | ❌ 未进入 |
| **`w_ff: Wrench` 表述是否已删除** | ✅ 已删除（§3.1）；`controller → wrench → mixer` **保留** |
| **是否静默改写冻结条文** | ❌ 无：新增 AC-9b、修订处均标注原因，并在 §3.3 记录修订纪律 |
| 与 D-033 冲突？ | ❌ 无（前馈位置约束不变） |
| 与 D-036 冲突？ | ❌ 无（姿态环仍无积分、不消费 `AllocationFeedback`） |
| 与 D-037 冲突？ | ⚠️ **部分**：`max_tilt_rad` 在 `control` 组内**迁移**。D-037 冻结的是**分组结构**（五个分组与 `ControlParams` 形状），本次**未改动分组形状**；组内键变动记入 D-043 并将在 Phase 3B-3 提升 `schema_version` |
| 与 D-038 冲突？ | ❌ 无（未引入任何文件读取；键名仅出现在设计文档中，`AT-4b` 已说明该边界） |
| 与 D-039 / D-040 冲突？ | ❌ 无（口径一致：三轴独立、两个开关、陀螺前馈仅在速率环） |
| 本次改动的文件 | `docs/architecture.md`（ADR D-041…D-044 + §10.6 + 路线图）· 新增本文件 · `docs/control/attitude_controller_design.md`（§7.2/§9/§12/§13 同步）· `docs/control/attitude_control_interface.md`（**首次修订**，§3.1） |

---

## 7. 尚未裁决 / 遗留项

| ID | 事项 | 现状 | 归属 |
|---|---|---|---|
| **P3B2-O-3** | 二阶参考模型（`ω_n`、`ζ`）是否引入 | 本阶段不引入；若引入按 D-032 Q-2 归 `control.attitude.*` | 后续阶段 |
| **P3B2-O-4** | 是否需"独立关闭姿态环"开关 | 暂不增设（用增益=0 表达）；注意 AT-25：`enable_rate_ff=false` 会连带关闭 P 通路 | Phase 3B-3 |
| **P3B2-O-5** | `max_tilt_rad` 是否允许 `x`/`y` 分开上限 | 建议单键共用 | Phase 3B-3 |
| **P3B2-O-6** | `ε_e` / `ε_α` 是否统一为"实现层数值常量" | 建议统一（CL-3 先例） | Phase 3B-3 |
| **P3B2-O-7** | `R2-V-01…13` 的正式验证编号 | 未分配 | 负责人（与 `P3A-O-5`、`P3B1-O-8` 合并） |
| **P3B2-O-8** | `AT-N7` 分离条件由谁强制（参数校验 / 测试 / 两者） | 建议两者 | Phase 3B-3（可能需 `core/params` 变更 ⇒ ADR） |
| **P3B2-O-9**（**新增**） | `max_yaw_rate` 键名是否确认带后缀 `max_yaw_rate_radps` | 建议带后缀（单位后缀纪律） | 负责人（Phase 3B-3 落盘前） |
| **P3B1-O-4 / O-7** | `control` 填值 + schema 提升 + `bool` 承载；`ε_α` 归属 | 未执行（D-044 要求与 3B-3 一并处理） | Phase 3B-3 |
| **N-7 / P-1** | `SimulationParams` 装载归属 | 仍未定 | 接口层 |

---

## 8. 下一步（**不属本次交付**）

**Phase 3B-3（Inner Loops Implementation）** 入口条件：

1. **首要任务**：按 **D-044 §5.3** 的 9 项清单**一次性**完成键迁移/新增/填值/版本提升
   （含 `bool` 键承载裁决 `P3B1-O-4`、`P3B2-O-9` 键名确认）；
2. 实现顺序：`core` 不动 → `controllers/rate`（含唯一 anti-windup）→ `controllers/attitude`
   → 跨环恒等测试；
3. 必测：`R2-V-05`（分离条件 `kp_att_i ≤ kp_rate_i / 5`，守护稳定性）与
   `R2-V-11`（`ω_ref` 语义恒等，守护坐标系正确性）；
4. 遵守 **D-041**（`AttitudeCommand` 两字段、无 `Wrench`）、
   **D-042**（`w_ff` 已删除）、**D-043**（限幅键归属）、
   **D-033 / D-036 / D-038 / D-039 / D-040**。

> **本阶段在此停止，等待审核。** 未实现任何控制器代码，未进入 Phase 3B-3。
