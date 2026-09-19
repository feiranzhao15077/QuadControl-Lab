# Phase 3B-1 审核裁决记录 (Phase 3B-1 Decision Record)

> **状态: FROZEN (Phase 3B-1 审核通过)**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 3B-1 — Rate Controller Mathematical Design（审核完成）**
> 基线: `HEAD = 67abea4`（Phase 2.6）+ Phase 3A 裁决 D-033…D-037
> 上游依据: [`rate_controller_design.md`](rate_controller_design.md)（设计冻结稿）·
> [`../architecture.md`](../architecture.md) §9（ADR Log）§10.5（Phase 3B-1 裁决同步）·
> [`attitude_control_interface.md`](attitude_control_interface.md)（Phase 3A，FROZEN）·
> [`phase3_decisions.md`](phase3_decisions.md)（D-033…D-037）
>
> **本文件是 Phase 3B-1 三项裁决的权威记录。** 它**不实现**控制器、**不进入** Phase 3B-2，
> 并且**不修改** `core/`、`configs/*.yaml`、`controllers/` 中的任何内容。
> 三项裁决同时登记为 `docs/architecture.md` 的 **D-038 / D-039 / D-040**。

---

## 1. 裁决索引

| # | 开放项 | 指令事项 | 冻结对象 | 本文条款 | ADR |
|---|---|---|---|---|---|
| ① | **P3B1-O-1** | `I` 的获取方式 | **依赖注入**；控制器不读配置文件、不依赖 `ParamLoader` | **P3B1-1** | **D-038** |
| ② | **P3B1-O-5** | 前馈开关归属与命名 | 归属 `control.rate`；两个开关 **`enable_rate_ff`** / **`enable_gyro_ff`** | **P3B1-2** | **D-039** |
| ③ | **P3B1-O-6** | 增益结构 | **三轴独立参数**（Roll / Pitch / Yaw 分别配置），**不采用共享缩放** | **P3B1-3** | **D-040** |

**编号消歧**：`P3B1-O-*` 为 [`rate_controller_design.md`](rate_controller_design.md) §12 的开放项编号，
与 Phase 3A 的 `P3A-O-*`、`architecture.md` §10.1 的历史 `O-1…O-8` 均为**不同编号空间**，
引用时必须带 `P3A-` / `P3B1-` 前缀。

---

## 2. P3B1-1 — 惯量矩阵依赖注入（对应 ADR **D-038**，关闭 **P3B1-O-1**）

### 2.1 裁决文本

1. **惯量矩阵 `I` 使用依赖注入（dependency injection）**：
   `I`（kg·m²，Body FLU）由**调用方/入口/测试夹具**提供给控制器。
2. **控制器不读取配置文件**：`controllers/**` 中**不得**出现任何文件 I/O、
   路径拼接或 YAML 解析。
3. **控制器不依赖 `ParamLoader`**：`controllers/**` **不得** `import core.params`
   的装载入口（`ParamLoader` / `load_*` 等），也**不得**持有其返回值用于"需要时再取参数"。
4. `I` 的**组合**（公式 RC-U2 的负号约定）发生在**注入点之外**——
   即由入口/夹具按 D-1 组合后注入，或采用 `core/` 的既有纯代数组合点。

### 2.2 后果与边界

| 项 | 结论 |
|---|---|
| 控制器构造签名 | 接收**只读** `I`（或等价的注入对象）作为显式入参；**不接收** `QuadParams` 用于取惯量 |
| 规则 A4 的口径 | 控制器**不 import `core/dynamics`**（架构图依赖 `STATE → 控制层`，无 `DYN → 控制层`）；惯量作为**数据**流入，不作为**模块**依赖流入 |
| 规则 A7 的口径 | 只有 `core/params` 允许接触文件系统；控制器连"参数对象"都不持有 ⇒ A7 的约束被**更强**地满足 |
| 重复实现风险 | 公式 RC-U2 的负号约定**不得**在 `controllers/**` 内二次实现（单一组合点） |
| 测试可注入性 | ✅ `I` 可直接注入**合成**惯量（`Ixy/Ixz/Iyz ≠ 0` 亦然）⇒ R1-V-02 / R1-V-03 可在任意 `I` 上验证 |
| 与 `P3B1-O-4` 的关系 | 参数**填值**与 schema 提升仍属 Phase 3B-3；本节只冻结**依赖方向**，不改任何 YAML |

### 2.3 依据

* `architecture.md` 规则 A4 / A6 / A7（参数注入、禁止模块自读配置）。
* `rate_controller_design.md` RC-U3 / RC-P1 / RC-P2 与 §12 `P3B1-O-1`。
* 与 `attitude_control_interface.md` AC-3（控制层只依赖 `core/state` 与 `core/mixer` 的输出契约）一致。

---

## 3. P3B1-2 — 前馈开关归属 `control.rate`（对应 ADR **D-039**，关闭 **P3B1-O-5**）

### 3.1 裁决文本

1. **前馈开关归属 `control.rate`**（参数文件 `configs/quad_params.yaml` 的 `control` 分组）。
2. **两个独立开关，键名冻结**：

| 键（**冻结**） | 类型 | 默认 | 作用 |
|---|---|---|---|
| `control.rate.enable_rate_ff` | `bool` | `true` | 角速度参考前馈（公式 RC-FF1-a，即 `omega_ref_body_radps` 参与误差构造） |
| `control.rate.enable_gyro_ff` | `bool` | `true` | 陀螺前馈补偿（公式 RC-FF1-c，即 `ω_b × (I ω_b)` 加性进入 `τ_cmd`） |

3. **两个开关必须相互独立**：任一为 `false` 时，另一开关的行为**完全不受影响**；
   关闭某通道后，输出必须与"从未实现该通道"的版本**逐分量相等**（R1-V-09）。

### 3.2 语义澄清（重要，避免与 Phase 3B-1 术语混淆）

| 通道 | Phase 3B-1 旧标识 | 现在冻结的开关 | 数学位置 | 是否加性前馈 |
|---|---|---|---|---|
| 速率前馈 | FF-1 | **`enable_rate_ff`** | 进入**误差**（RC-E1），不是加性项 | ❌ 不进 `u_ff` |
| 陀螺前馈 | FF-3 | **`enable_gyro_ff`** | 加性进入 `τ_cmd`（RC-U7） | ✅ |
| 角加速度前馈 | FF-2（`alpha_ref_body_radps2`） | **本次未设开关** | 加性进入 `u_ff`（RC-U5） | ✅ |

> **注意**：`enable_rate_ff` 关的是**速率前馈**（参考角速度），**不是**角加速度前馈。
> 角加速度前馈 `alpha_ref_body_radps2` 当前**没有独立开关**——它由姿态环/参考模型
> **可选提供**，缺失时按 RC-FF3 取显式零。若后续需要第三个开关
> `enable_alpha_ff`，属**新增键**，须走 ADR（记为 `P3B1-O-9`，见 §5）。

### 3.3 依据与工程理由

* `rate_controller_design.md` RC-FF2（"每条前馈通道必须可独立关闭，且关闭时必须可观测"）；
  D-033 明文要求前馈"可关闭、可观测"。
* **为什么归属 `control.rate` 而非 `simulation_params.yaml`**：它们是**控制设计选择**，
  不是数值方法参数。判据见 `attitude_control_interface.md` AC-37 第三条
  （"控制设计与调参结果 ⇒ `control`"，即使带 bool/开关性质）。
* **为什么是两个开关而不是一个**：陀螺前馈是 D-12 的**已知模型项**，速率前馈是**参考通路**；
  二者的对照实验目的不同（前者验"模型前馈是否必要"，后者验"参考是否应直通"），
  合并会导致无法独立归因。

### 3.4 已知的 schema 张力（不阻塞本裁决，登记为 `P3B1-O-4` 的一部分）

`core/params/schema.py` 的 `ControlParams.rate` 类型为 `Mapping[str, float] | None`，
本裁决要求其中含两个 **`bool`** 键。**本阶段不改 schema**；
Phase 3B-3 填值时一并处理（放宽类型 / 用 `0.0|1.0` 表示 / 另设承载）。

---

## 4. P3B1-3 — 三轴独立控制参数（对应 ADR **D-040**，关闭 **P3B1-O-6**）

### 4.1 裁决文本

1. **采用三轴独立控制参数**：Roll（`x`）/ Pitch（`y`）/ Yaw（`z`）**分别配置**。
2. **不采用共享缩放**：取消 Phase 3B-1 §7.1 提议的
   `kp_body_radps`（共用）+ `kp_yaw_scale`（偏航相对缩放）**两键方案**。
3. `Kp` / `Ki` / `Kd` 三个增益**全部**三轴独立。
4. 对称性（`Ixx = Iyy`，CF-1 / CF-13）**不再由参数结构表达**，而是作为
   **可验证的期望性质**：`R1-V-04` 断言滚转/俯仰通道的**数值**相同，
   而不是结构上被强制相同。**参数值不相等即为配置错误**（须由参数校验或测试发现）。

### 4.2 冻结的键表（`control.rate` 全量）

| 键（**冻结**） | 单位 | 量纲 | 说明 |
|---|---|---|---|
| `control.rate.kp_roll` | 1/s | s⁻¹ | 滚转轴比例增益 |
| `control.rate.kp_pitch` | 1/s | s⁻¹ | 俯仰轴比例增益 |
| `control.rate.kp_yaw` | 1/s | s⁻¹ | 偏航轴比例增益 |
| `control.rate.ki_roll` | 1/s² | s⁻² | 滚转轴积分增益 |
| `control.rate.ki_pitch` | 1/s² | s⁻² | 俯仰轴积分增益 |
| `control.rate.ki_yaw` | 1/s² | s⁻² | 偏航轴积分增益 |
| `control.rate.kd_roll` | 无量纲 | — | 滚转轴微分增益 |
| `control.rate.kd_pitch` | 无量纲 | — | 俯仰轴微分增益 |
| `control.rate.kd_yaw` | 无量纲 | — | 偏航轴微分增益 |
| `control.rate.integral_limit_body_rad` | rad | rad | `ξ_max`：积分状态数值保护上限（RC-I7） |
| `control.rate.u_max_body_radps2` | rad/s² | rad·s⁻² | 命令角加速度限幅 `u_max`（公式 RC-U13） |
| `control.rate.torque_limit_body_Nm` | N·m | N·m | 力矩分量限幅（控制器侧，**非** mixer 的 clip） |
| `control.rate.enable_rate_ff` | `bool` | — | 速率前馈开关（D-039） |
| `control.rate.enable_gyro_ff` | `bool` | — | 陀螺前馈开关（D-039） |

> **合计 14 键**。`integral_limit` / `u_max` / `torque_limit` **保持逐向量共用**
> （它们作用在三分量向量 `ξ` / `u` / `τ` 上，本就按分量逐项施加），
> 因此**不是**"共享缩放"——共享缩放指的是**增益**，已按本裁决取消。

### 4.3 数学形式（冻结，替换 RC-U12）

```
[公式 RC-U12']   Kp = diag(kp_roll, kp_pitch, kp_yaw)
                 Ki = diag(ki_roll, ki_pitch, ki_yaw)
                 Kd = diag(kd_roll, kd_pitch, kd_yaw)
```
* **变量意义**: 三轴**独立配置**的对角增益矩阵；`diag(·)` 为对角构造
* **单位**: `Kp` 1/s；`Ki` 1/s²；`Kd` 无量纲
* **坐标系**: **b (FLU)**（轴序固定 `x_b`=roll、`y_b`=pitch、`z_b`=yaw，`coordinate_convention.md`）

### 4.4 后果

| 项 | 结论 |
|---|---|
| 轴序冻结 | `x`→roll、`y`→pitch、`z`→yaw（与 `coordinate_convention.md` §8 一致） |
| 对称性 | 由**测试**保证（`R1-V-04`），不由结构强制；`kp_roll = kp_pitch` 是**期望值**，其偏离必须被测试发现 |
| 满 3×3 增益矩阵 | 仍然**禁止**（RC-U14：不可读、审核困难；轴间解耦若真需要，走 ADR） |
| 偏航特异性 | 由**独立数值**表达（不再需要 `yaw_scale` 键） |
| 参数污染检查 | 14 个键全部必须在源码中以"从注入配置读取"的方式出现，禁止字面量（RC-P3） |

### 4.5 依据

* `rate_controller_design.md` §7.1 注与 §12 `P3B1-O-6`（原文已指出逐轴独立"等价写法是三键，结构会变"）。
* `parameter_management.md` §4.1（单位后缀 + 坐标/轴语义清晰化）；
  RC-U14（对角结构使三轴可独立验证）。

---

## 5. 未纳入本次裁决 / 遗留项

| ID | 事项 | 现状 | 归属 |
|---|---|---|---|
| **P3B1-O-2** | 逐轴条件积分（依据 `achieved_wrench` 与 `requested_wrench` 逐轴差） | **v1 不启用**（整向量门控，RC-AW5 / RC-I6） | Phase 3B-3（若需要，走 ADR） |
| **P3B1-O-3** | D 项输入用 `ω̇^(meas)` 还是 `α_ref − ω̇^(meas)` | **v1 用 `ω̇^(meas)`**（RC-U9 / RC-U11，未变） | Phase 3B-2 评估 |
| **P3B1-O-4** | `control` 参数**填值** + `meta.schema_version` 提升（当前 `2.2.0`）+ `bool` 键的承载方式 | 未执行；本阶段**不改任何 YAML** | Phase 3B-3 |
| **P3B1-O-7** | `ε_α`（`alpha` 门控容差）归属：参数 vs 实现层常量 | 倾向**实现层常量**（与 `ALLOCATION_TOLERANCE_RADPS2` 同类） | 负责人 / Phase 3B-3 |
| **P3B1-O-8** | `R1-V-01…13` 的正式验证编号 | 未分配（编号空间属 `validation_plan.md`） | 负责人（与 `P3A-O-5` 合并） |
| **P3B1-O-9**（**新增**） | 角加速度前馈是否也需要独立开关（`enable_alpha_ff`）？ | 本次只裁决两个开关（D-039）；`alpha_ref` 目前"可选提供、缺失取零" | Phase 3B-2 |

---

## 6. 一致性核对（本次同步自检）

| 检查项 | 结果 |
|---|---|
| 改动 `core/**` | ❌ 未改动 |
| 改动 `configs/*.yaml` | ❌ 未改动（`control.rate` 仍为 `null`；两个文件哈希不变） |
| 产生控制代码（`controllers/**/*.py`） | ❌ 仍为 **0** |
| 实现 PID / anti-windup | ❌ 无 |
| 进入 Phase 3B-2 | ❌ 未进入 |
| 与 D-033（前馈在 controller 侧）冲突？ | ❌ 一致（两个开关只控制**控制器侧**前馈通道） |
| 与 D-034 / D-036 冲突？ | ❌ 无（门控与"积分仅在本环"未变） |
| 与 D-037（`control` 结构冻结）冲突？ | ⚠️ **部分**：三轴独立 + 两个 `bool` 键改变了 `control.rate` 的**键集合**。D-037 冻结的是**分组结构**（`rate`/`attitude`/`altitude`/`position`/`limits` 与 `ControlParams` 形状），本裁决在**组内键**层面细化，并**未**改动分组结构；`Mapping[str, float]` 与 `bool` 的类型张力记入 `P3B1-O-4`，在 Phase 3B-3 填值时一并解决 |
| 是否新增 `simulation_params.yaml` 键？ | ❌ 无 |
| 本次改动的文件 | `docs/architecture.md`（ADR + 开放项 + 路线图同步）· 新增本文件 · `docs/control/rate_controller_design.md`（状态与 §4/§5/§7/§10/§12 同步） |

---

## 7. 下一步（**不属本次交付**）

**Phase 3B-2（Attitude Controller Mathematical Design）** 入口条件：

1. 遵守 **D-036**：姿态环**无积分**；
2. 遵守 **D-033**：前馈在 controller 侧、分配前叠加；
3. 向速率环提供 `omega_ref_body_radps`，并按需提供 `alpha_ref_body_radps2`
   （其开关问题见 `P3B1-O-9`）；
4. 与本环一致：姿态环的**输出侧**不得引入 `ParamLoader` 依赖（D-038 的依赖方向适用于全部控制层）。

> **Phase 3B-2 之后**才是编码阶段（Phase 3B-3）：届时创建
> `controllers/rate/*.py`、`controllers/attitude/*.py`，并填 `control.*` 数值。
>
> **本阶段在此停止，等待审核。** 未实现任何控制器代码，未进入 Phase 3B-2。
