# Phase 3B-3a 决策记录：控制参数体系与 ParamLoader 支持

> **状态: 设计冻结稿 — 待负责人评审 (Phase 3B-3a)**
> 文档版本: `0.1.0` ｜ 阶段: **Phase 3B-3a — Control Parameter System Migration**
> 基线: `HEAD = 67abea4`（Phase 2.6）+ D-033…D-044
> 上游依据: [`rate_controller_design.md`](rate_controller_design.md)（Phase 3B-1，FROZEN）·
> [`attitude_controller_design.md`](attitude_controller_design.md)（Phase 3B-2，FROZEN）·
> [`phase3b1_decisions.md`](phase3b1_decisions.md)（D-038…D-040）·
> [`phase3b2_decisions.md`](phase3b2_decisions.md)（D-041…D-044）·
> [`../parameter_management.md`](../parameter_management.md)（§2/§4.2/§5/§6/§8）
>
> **本文只记录参数体系迁移的决策。** 本阶段**不实现任何控制器**：
> `controllers/**/*.py` 仍为 **0**，`core/params` 只做"读入 + 校验 + 冻结"，
> 不含任何控制律（C10）。
> 本文标识符：**`P3B3A-*`**（本阶段条款）、**`P3B3A-O-*`**（开放项）。
> 本阶段的三项裁决登记为 `docs/architecture.md` 的 **D-045 / D-046 / D-047**。

---

## 1. 决策索引

| # | 事项 | 决策 | 本文条款 | ADR |
|---|---|---|---|---|
| ① | 控制参数的**数据结构** | `control` 组**类型化**（不再是 `Mapping[str, float]`）；boolean 开关为**真 bool**；`rate`/`attitude` **必填** | **P3B3A-1** | **D-045** |
| ② | `max_tilt_rad` / `max_yaw_rate` 的**落盘位置** | 按 D-043 落 `control.attitude`；`limits.max_tilt_rad` 的**副本被拒绝** | **P3B3A-2** | **D-046** |
| ③ | `schema_version` | `2.2.0` → **`2.3.0`**（破坏性键变更，须提升；附 ADR） | **P3B3A-3** | **D-047** |
| ④ | 基准数值 | 允许填入 **baseline 控制参数**，全部标注 CH/DV，`simulation baseline` / `not physical identification` | **P3B3A-4** | （D-045 的落地） |
| ⑤ | 本阶段**不做**什么 | **不实现控制器**、不改 `core/{state,dynamics,motor,mixer}`、不改冻结数学公式 | **P3B3A-5** | — |

---

## 2. P3B3A-1 — 为什么控制参数进入 `quad_params.yaml`（对应 ADR **D-045**）

### 2.1 判据：按**性质**分文件，不按"是否带时间量纲"

`parameter_management.md` §2（SEP-1…SEP-4，裁决 D-023）把两个文件按**性质**分开：

| 文件 | 收什么 | 例子 |
|---|---|---|
| `configs/simulation_params.yaml` | **数值方法**选择 | 步长、积分器、随机种子、浮点类型、日志率、四元数再归一化策略 |
| `configs/quad_params.yaml` | **物理**事实 + **控制设计**选择 | 质量/惯量/系数（物理）；`control.*`（设计） |

**核心判据（AC-37 第三条，本阶段沿用）**：一个量只要它是"**控制器的设计选择**"，
就属于 `control`，**即使它带频率或时间量纲**。

* `kp_rate_*` 的量纲是 1/s（频率）；
* `max_tilt_rad` 的量纲是 rad（角度）；
* `max_yaw_rate_radps` 的量纲是 rad/s（角速率）。

它们都**不是**数值方法参数。若把 `ω_rate = 20 rad/s` 放进
`simulation_params.yaml`，"模型变了"与"调参变了"就无法区分——这正是 SEP-1…SEP-4
要防止的事。裁决 **D-032 Q-2** 对二阶参考模型参数明确规定了这一点；本阶段把它推广到
全部控制参数。

### 2.2 为什么是**类型化**数据类，而不是 `Mapping[str, float]`

Phase 2 的 schema 把每个控制组声明为 `Mapping[str, float] | None`。它有两个**实际缺陷**：

| 缺陷 | 后果 | 本阶段的处理 |
|---|---|---|
| **装不下 boolean** | `enable_rate_ff` / `enable_gyro_ff`（D-039）只能以 `0.0`/`1.0` 表达 ⇒ "前馈关闭"与"增益为零"在数据上不可区分 | 定义 **`RateControlParams`**，两个开关为 `bool`，用 `_GroupReader.flag` 读取；YAML 里写 `0`/`1` 会被**拒绝**（`ParamValueError`） |
| **键集不可校验** | 任意键都能通过；D-040 改名后，旧键 `kp_rate` 仍能被"加载"却**永不被读取**——文件看起来已配置，实际无效果 | 每个组有**冻结键集**，未知键报 `ParamValueError`（`_reject_unknown_keys`），`null` 组报 `ParamMissingError`（V1） |

类型化的另一个收益：`mypy` 可以在**编译期**发现"控制器读了一个不存在的增益"，
而映射形式只能等到运行时。

### 2.3 冻结的数据结构

```
ControlParams
    |
    +-- RateControlParams          (14 键，必填)
    +-- AttitudeControlParams      ( 5 键，必填)
    +-- AltitudeControlParams      (Phase 4，可为 None / 空)
    +-- PositionControlParams      (Phase 4，可为 None / 空)
    +-- ControlLimits              (max_thrust_N，可为 None)
```

* **不允许 `Any`**：`AltitudeControlParams` / `PositionControlParams` 是**显式空数据类**，
  不是 `Mapping[str, Any]`。这是"未设计的环不得承载未文档化增益"的类型级表达。
* **`rate` / `attitude` 必填**（V1）：Phase 3B-1/3B-2 的设计已冻结，
  "没有配置控制器"不再是诚实的状态。
* **`altitude` / `position` / `limits.max_thrust_N` 保持可选**（CL-1）：
  它们**尚无冻结设计**（Phase 4），填入占位增益比留空更不诚实。

### 2.4 新增的校验（本阶段的实现澄清，编号续 CL-3）

| 编号 | 内容 |
|---|---|
| **CL-4** | **控制增益是频率**。`kp_*`（1/s）与 `ki_*`（1/s²）**必须严格为正**：零增益会**静默关闭一个环**，它与"已配置但无效"无法区分 ⇒ 报 `ParamValueError`。`kd_*`（无量纲）只需非负（负值意味着负阻尼）。 |
| **CL-5** | **限幅必须有意义**。`max_tilt_rad ∈ (0, π/2]`（超过 90° 不能构成倾角误差上界）；`max_yaw_rate_radps > 0`；积分上限与 `u_max` 等非负。这些边界用于捕捉**单位错误**（把度数写进 `_rad` 键），不是表达调参意见。 |

> **V1 未被放宽**：`null` 仍是硬错误。本阶段只是把"哪些键必须存在"这一范围，
> 按"设计是否已冻结"重新划定（`rate`/`attitude` 从可选变为必填），
> 而不是让 `null` 变得可接受。`tests/unit/test_control_params.py` 第 5 节专门验证这一点。

---

## 3. P3B3A-2 — `max_tilt_rad` 与 `max_yaw_rate` 的落盘位置（对应 ADR **D-046**）

### 3.1 决策

| 键 | 落盘位置 | 来源 |
|---|---|---|
| `control.attitude.max_tilt_rad` | `control.attitude` | **自 `control.limits` 迁入**（落实 D-043） |
| `control.attitude.max_yaw_rate_radps` | `control.attitude` | **新增**（落实 D-043） |
| `control.limits.max_thrust_N` | `control.limits` | 保留（属外环/分配器域，Phase 4 填值） |
| `control.limits.max_tilt_rad` | — | **删除**；残留副本被**显式拒绝** |

### 3.2 为什么迁移而不是保留副本

一个物理限幅只能有**一个家**（`parameter_management.md` §6：不允许双数据源）。
两份 `max_tilt_rad` 一旦不一致，控制器用哪一个就成了隐式决定，
而"隐式决定"正是本项目反复禁止的（FB-4 / NF-1 同源精神）。

因此 `control.limits.max_tilt_rad` **不是被忽略，而是被拒绝**，
并给出指向迁移目标的错误信息（`_read_control` 中的显式检查）。

### 3.3 `max_yaw_rate` 的键名

采用 **`max_yaw_rate_radps`**（带单位后缀），遵守
`parameter_management.md` §4.1"单位后缀写入键名"的纪律；
`max_tilt_rad` 原键名已含 `_rad`，沿用。
（该命名口径的确认见 §7 `P3B3A-O-1`。）

---

## 4. P3B3A-3 — schema 版本提升（对应 ADR **D-047**）

### 4.1 版本判定（先判据，再结论）

`parameter_management.md` §4.2 规定："**破坏性**键/单位/语义变更必须提升 `schema_version`"，
§8 规定破坏性变更须**同时**提升版本并新增 ADR。逐条核对本次改动：

| 改动 | 是否破坏性？ | 说明 |
|---|---|---|
| `control.limits.max_tilt_rad` **被删除**（迁至 `control.attitude`） | ✅ **是** | 引用旧键的消费者会加载失败——这是**有意的**（静默失效更危险） |
| `control.rate` / `control.attitude` 由**可选变必填** | ✅ **是** | 旧文件（`null`）从"可加载"变为"硬错误" |
| 控制组由 `Mapping[str, float]` 变为**类型化数据类** | ✅ **是** | 字段访问方式与可用字段集都变了；`bool` 键此前**无法表示** |
| 新增 19 个控制键 | ✅ 是 | 新增键本身属 schema 变化 |
| **物理量数值** | ❌ 否 | body/frame/motor/mixer/environment/estimation **一个数值都没改** |

**结论：这是破坏性变更，必须提升版本。**

### 4.2 版本号选择

`2.2.0` → **`2.3.0`**。理由（对照项目既有先例）：

* `2.2.0` 的 `minor` 位（`2.1.0 → 2.2.0`）曾用于"**新增键**"（`mixer.saturation_strategy`、
  `mixer.allocator_output`）；
* `2.1.0` 曾用于"**删除键 + 语义细化**"（移除 `frame.rotors[i].position_body_m`）；
* 本次是"删除键 **+** 新增键 **+** 可选性收紧 **+** 类型化"，**同属一个 `major = 2` 世代内**；
* `major` 位保留给"分组结构本身改变"（例如新增或删除 `meta`/`body`/… 级别的顶层组）。
  本次**未**改变顶层分组集合（`meta`/`body`/`frame`/`motor`/`mixer`/`environment`/
  `estimation`/`control` 全部保留），故**不提升 `major`**。

### 4.3 是否需要 bump `baseline_id` / `simulation_params.yaml`？

**不需要，且不允许**：

* `baseline_id` 属 `simulation_params.yaml`（裁决 N-6 / D-026），其 bump 条件是
  **该文件的任何值被改动**。本次**零改动** `simulation_params.yaml` ⇒ 不 bump。
* 控制参数不是"数值方法"，更不得为它们在该文件里新增键（B-1 阶段已由 **D-035** 否决同类提案）。

### 4.4 哈希与溯源后果（SEP-3）

`quad_params.yaml` 的**文件字节**变了 ⇒ SHA-256 变化，必须重新记录：

| 阶段 | SHA-256 |
|---|---|
| Phase 2.6 | `8ea2ba682491fa020c9ca77a063912ae4e19b2c8e13030fbad859aba84551d64` |
| **Phase 3B-3a** | **`c9ea75d6e126e9e4b2f88d4a10063c7083fa000a652757c201c6215e664a2ccf`** |

已同步至 `docs/reference/baseline_vehicle.md` §4（并保留哈希历史，
说明"为什么变了"）。`tests/unit/test_baseline_config.py` 会强制该文档与文件一致。

> **重要区分**：**文件哈希变了 ≠ 物理基准变了**。物理量一个都没动；
> 变的是"控制参数的承载方式与内容"。因此 `tests/physics/` 的物理结论全部不受影响
> （本阶段 pytest 结果可证）。

---

## 5. P3B3A-4 — 基准控制数值（`simulation baseline` / `not physical identification`）

### 5.1 数值来源与标注纪律

本阶段**允许**填入基准控制参数，条件是每个数值都必须：

1. **有单位**（键名后缀 + 注释中的量纲）；
2. **有注释**（YAML 内逐键说明）；
3. **有来源说明**（`docs/reference/baseline_vehicle.md` §2.6 给出可复算推导）；
4. **标注性质**：**`simulation baseline`** / **`not physical identification`**
   ——不得被引用为任何真实飞控的数值。

**没有引用任何不存在的来源。** 全部取值来自本项目**已冻结的设计文档公式**
（RC-U4'、AT-C1、AT-N7、AT-C4a/C4b），或标注为**声明选择（CH）**。

### 5.2 键清单（`control.rate` 14 键 + `control.attitude` 5 键）

**`control.rate`**（Phase 3B-1，D-039/D-040）：

| 键 | 值 | 单位 | 类别 |
|---|---|---|---|
| `control.rate.kp_rate_roll` | `20.0` | 1/s | CH-1 |
| `control.rate.kp_rate_pitch` | `20.0` | 1/s | CH-1（X 对称） |
| `control.rate.kp_rate_yaw` | `20.0` | 1/s | CH-1 |
| `control.rate.ki_rate_roll` | `4.0` | 1/s² | DV（`kp²/100`） |
| `control.rate.ki_rate_pitch` | `4.0` | 1/s² | DV |
| `control.rate.ki_rate_yaw` | `4.0` | 1/s² | DV |
| `control.rate.kd_rate_roll` | `0.05` | — | CH-3（声明选择，见 §5.3） |
| `control.rate.kd_rate_pitch` | `0.05` | — | CH-3 |
| `control.rate.kd_rate_yaw` | `0.05` | — | CH-3 |
| `control.rate.integral_limit_body_rad` | `4.0` | rad | DV（`kp/5`） |
| `control.rate.u_max_body_radps2` | `60.0` | rad/s² | CH-5（`3·kp`） |
| `control.rate.torque_limit_body_Nm` | `5.0` | N·m | CH-6 |
| `control.rate.enable_rate_ff` | `true` | — | CH-7（**bool**） |
| `control.rate.enable_gyro_ff` | `true` | — | CH-8（**bool**） |

**`control.attitude`**（Phase 3B-2，D-040/D-043）：

| 键 | 值 | 单位 | 类别 |
|---|---|---|---|
| `control.attitude.kp_att_roll` | `4.0` | 1/s | CH-9（`kp_rate/5`） |
| `control.attitude.kp_att_pitch` | `4.0` | 1/s | CH-9 |
| `control.attitude.kp_att_yaw` | `4.0` | 1/s | CH-9 |
| `control.attitude.max_tilt_rad` | `0.5235987755982988` | rad | CH-10（= 30°） |
| `control.attitude.max_yaw_rate_radps` | `2.0` | rad/s | CH-11 |

### 5.3 诚实标注：`kd_rate_*` 是**声明选择**，不是推导结果

`kd_rate_* = 0.05` 的精确闭环阻尼比**没有**冻结文档给出闭式：
Phase 3B-1 §6.3 只冻结了**姿态环**的二阶解析式（AT-N5/N6），
速率环自身的 `ζ(Kd)` 依赖"速率环被当作一阶环节"这一近似的展开阶数。

因此本值标注为 **CH-3 声明选择**（目标：中等阻尼且不过分放大差分角加速度噪声），
其闭环效果属 Phase 3B-3b/3c 的数值验证内容。
**不**在文档中给出未经验证的闭式——把声明选择伪装成推导是更严重的错误。

### 5.4 一致性断言（已进测试）

`tests/unit/test_control_params.py` 逐条复算：

| 断言 | 对应冻结条件 |
|---|---|
| `kp_att_* ≤ kp_rate_*/5` | **AT-N7**（级联分离，跨环稳定性唯一条件） |
| `ki_rate_* = kp_rate_*²/100` | CH-2 |
| `integral_limit = kp_rate/5` | CH-4 |
| `max_tilt_rad = radians(30°)` 且 ∈ (0, π/2] | CH-10 / CL-5 |
| `u_max·Ixx ≤ torque_limit` 且 `u_max ≤ 0.2·(可达滚转角加速度)` | CH-5/CH-6 权限自洽 |
| `max_yaw_rate_radps < kp_rate_yaw` | AT-C4b（上限须是限制环节） |
| roll 与 pitch 数值相等 | D-040（对称性由**测试**断言，非结构强制） |

---

## 6. P3B3A-5 — 为什么本阶段**不实现控制器**

1. **阶段边界已冻结**：D-044 明确"键迁移 + 新增 + 填值 + 版本提升属 Phase 3B-3"，
   而**控制器实现**需要 `controllers/rate`（含唯一 anti-windup）与
   `controllers/attitude` 的完整编码，属后续子阶段。本阶段只交付**参数体系**。
2. **先有参数，后有代码**：控制器的构造签名需要**已知的**参数键（D-038 要求依赖注入），
   若先写控制器再定 key，就会出现"代码迁就临时常量"的反模式
   （`parameter_management.md` §9）。
3. **可独立验证**：参数体系可以**完全**用单元测试验证（本阶段 pytest 覆盖），
   不需要闭环仿真。把它与控制器实现分开，使"参数对不对"与"控制律对不对"是两个
   可分别证伪的问题（P7 可验证）。
4. **禁止事项（本阶段明文）**：
   ❌ 写 PID ❌ 写 rate controller ❌ 写 attitude controller ❌ 修改 `core/dynamics`
   ❌ 修改 `core/mixer` ❌ 修改 `core/state` ❌ 放宽 `null` 规则 ❌ 引入 `pydantic`
   ❌ 引入任何新依赖 ❌ 修改冻结数学公式。

> **依赖声明**：本阶段**未引入任何新依赖**（无 `pydantic`，无其他包）。
> 参数层继续只依赖 `numpy`（经由 `core` 其他包）与 `PyYAML`，与 Phase 2 一致。

---

## 7. 开放项（待负责人裁决）

| ID | 问题 | 本文立场 | 影响 |
|---|---|---|---|
| **P3B3A-O-1** | `max_yaw_rate_radps` 的键名（带 `_radps` 后缀）是否确认？ | 建议**确认**（单位后缀纪律，`parameter_management.md` §4.1）；无后缀名需显式豁免该纪律 | 键名冻结 |
| **P3B3A-O-2** | 基准增益数值（CH-1…CH-11）是否接受作为 **simulation baseline**？ | 建议**接受**：它们由已冻结的设计公式导出并逐条可复算；`kd_rate_*` 已明确标注为**声明选择** | 决定闭环实验的起点 |
| **P3B3A-O-3** | `control.limits` 是否最终只需 `max_thrust_N`（甚至整体移除）？ | 建议**保留** `max_thrust_N`（Phase 4 使用）；若 Phase 4 决定不设该键，应走 ADR 移除 | 尾部键集合 |
| **P3B3A-O-4** | `AltitudeControlParams` / `PositionControlParams` 空类是否在 Phase 4 替换为真实字段？ | 是（Phase 4 设计后）；届时为破坏性变更，需再提升 `schema_version` | Phase 4 schema |
| **P3B3A-O-5** | `kp_att = kp_rate/5` 取**等号**（最激进合法值）是否可接受？ | 建议接受：AT-N6 给出 `ζ = √5/2 ≈ 1.118`（过阻尼、无超调）；若实验显示偏慢，可下调至 `kp_rate/6` 等（仍满足 AT-N7） | 姿态环响应速度 |
| **P3B1-O-2/O-3/O-7** | 逐轴条件积分、D 项输入形式、`ε_α` 归属 | 仍未裁决（Phase 3B-3b/3c） | 控制器实现细节 |
| **P3B1-O-8 / P3B2-O-7** | `R1-V-*` / `R2-V-*` 的正式验证编号 | 仍未登记 | 覆盖缺口编号 |

---

## 8. 交付与验证

| 项 | 内容 |
|---|---|
| 修改文件 | `core/params/schema.py`（类型化控制组）· `core/params/loader.py`（读取 + 新校验 CL-4/CL-5 + 未知键拒绝）· `core/params/__init__.py`（导出）· `configs/quad_params.yaml`（2.3.0 + control 基准值）· `docs/reference/baseline_vehicle.md`（§1.6/§1.7/§2.6/§4 哈希）· `tests/fixtures.py` · `tests/unit/test_params_loader.py` · `tests/unit/test_baseline_config.py` |
| 新增文件 | `tests/unit/test_control_params.py`（79 项）· 本文 |
| **未修改** | `core/state`、`core/dynamics`、`core/motor`、`core/mixer`、`configs/simulation_params.yaml`、`docs/theory/**`（冻结数学公式） |
| **未创建** | `controllers/**/*.py`（仍为 **0**）、`simulation/**/*.py`、`experiments/**/*.py` |
| 验证 | `pytest` 全绿；`ruff check`；`mypy core tests` |

> **本阶段在此停止**：控制参数体系可用，控制器实现**未开始**。
> 下一步 Phase 3B-3b/3c（控制器实现 + `R1-V-*`/`R2-V-*` 验证）需负责人另行指令。
