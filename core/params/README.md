# `core/params/` — 参数加载接口设计

> **状态: INTERFACE FROZEN (Phase 1) ｜ IMPLEMENTATION DEFERRED (Phase 2)**

本目录承载平台**唯一**的参数装载接口。Phase 1 按负责人指令"只设计，不实现复杂功能"
交付：**接口签名冻结，实现刻意留空**。

| 内容 | 状态 |
|---|---|
| 值对象（不可变数据类）定义 | ✅ 已冻结 |
| 异常分类体系 | ✅ 已冻结 |
| 装载器协议与公开函数签名 | ✅ 已冻结 |
| YAML 解析 | ❌ **未实现**（Phase 2） |
| 校验规则 V1–V11 | ❌ **未实现**（Phase 2） |
| 物理/动力学/控制/仿真代码 | ❌ 本目录**永不**包含 |

---

## 1. 文件清单

| 文件 | 职责 |
|---|---|
| `__init__.py` | 唯一公开出口，`__all__` 显式声明全部公开名字 |
| `schema.py` | 值对象、枚举、异常分类、装载器协议、公开函数签名 |
| `README.md` | 本文件：接口契约（**规范性**） |

`load_params()` 与 `load_simulation_params()` **当前一律抛出
`NotImplementedError`**。这是刻意的：Phase 1 不引入任何可运行行为。

---

## 2. 设计目标（为什么需要这一层）

Phase 0 已冻结两条硬约束：

1. **单一数据源**：`configs/quad_params.yaml` 是唯一物理参数来源；
2. **禁止硬编码**：代码中不得出现 mass / inertia / arm length / motor coefficient /
   **gravity** 的字面量。

要让这两条约束可执行，全平台必须只有**一个**获取参数的通道。本层就是这个通道。
因此本层的核心设计目标不是"读文件"，而是**让绕过成为不可能**。

---

## 3. 接口契约（规范性，8 条）

以下 8 条与 `docs/parameter_management.md` §7 一致，是 Phase 2 实现的验收标准。

| # | 契约 | 违反后的后果 |
|---|---|---|
| **C1** | **唯一入口**：全平台只有 `load_params()` 一个函数读取物理参数文件 | 出现第二来源，实验不可复现 |
| **C2** | **只读返回**：返回对象不可变（`frozen=True` 数据类） | 控制器可在运行期篡改参数，结果不可复现 |
| **C3** | **无全局可变状态**：禁止模块级可变缓存；参数对象显式逐层传递 | 测试间相互污染；并发不安全 |
| **C4** | **显式单位**：字段名保留单位后缀（`_kg`, `_m`, `_radps`, …） | "这个数是弧度还是度"的经典事故 |
| **C5** | **校验前置且完整**：装载时完成 V1–V11 全部校验，**一次报出全部违规项** | 逐个报错导致反复试错 |
| **C6** | **溯源随行**：结果携带源路径、内容 SHA-256、`schema_version`（`ParamProvenance`） | 实验结论无法追溯到确切参数版本 |
| **C7** | **禁止默认值**：任何 `dict.get(key, default)` 形式的物理参数取值都不允许 | 静默使用假参数，比报错危险得多 |
| **C8** | **测试注入走同一路径**：`from_mapping()` 必须复用完全相同的校验 | 测试绕过契约，形成"测试通过但生产失败" |

补充约束：

* **C9** — 本层**不记录墙钟时间**（`ParamProvenance` 刻意不含 timestamp）。
  可复现性只依赖 `(内容哈希, schema_version, commit)`。
* **C10** — 本层**不计算派生量**。旋翼位置、混控矩阵、悬停转速等派生量由
  `core/mixer/`、`core/motor/` 计算（`parameter_management.md` §6）。

---

## 4. 值对象 ↔ YAML 键的映射

所有字段名与 YAML 键**逐字对应**（含单位后缀），便于审计。

| 值对象 | YAML 组 |
|---|---|
| `Meta` | `meta` |
| `BodyParams` | `body` |
| `FrameParams` / `RotorSpec` | `frame` / `frame.rotors[i]` |
| `MotorParams` | `motor` |
| `MixerParams` | `mixer` |
| `EnvironmentParams` | `environment` |
| `EstimationParams` | `estimation` |
| `ControlParams` / `ControlLimits` | `control` / `control.limits` |
| `QuadParams` | 以上全部 + `provenance` |
| `SimulationParams` | `configs/simulation_params.yaml` |

### 4.1 关键设计决定

| 决定 | 理由 | 出处 |
|---|---|---|
| **`frame.rotors[i]` 只存 `id` 与 `spin`，不存位置** | 布局已冻结为 X ⇒ 位置由 `arm_length_m` 完全决定。同时存储会造成**双数据源**，与 C1 冲突 | `docs/theory/mixer_model.md` 公式 X-3/X-4 |
| **`mixer.mixing_matrix` 永远为 `None`** | 分配矩阵是**派生量**，由几何与 `k_T`/`k_Q` 推出；在参数文件中保留键位只是为了声明"禁止手工填写" | `docs/theory/mixer_model.md` 公式 X-7 |
| **`SpinDirection` 用 `+1/-1` 整数枚举** | 符号即语义；避免字符串 `"CW"` 与 `+1` 之间产生映射错误 | `docs/theory/motor_model.md` §2.3 |
| **`FrameLayout` 只有 `X` 一个成员** | 把"已冻结"编码进类型系统：新增布局必然是一次显式破坏性变更 | `docs/theory/assumption.md` A-10 |
| **`Vector3` 不含 frame 字段** | frame 由字段名后缀（`_body` / `_world`）唯一确定，重复存储会不一致 | `docs/theory/coordinate_convention.md` §0 |
| **`MixerParams.saturation_strategy` 冻结为 `"SA-3"`** | 超限处理是**设计选择**而非派生量，必须显式可审计；SA-3 为整体缩放（公式 X-22） | `docs/theory/mixer_model.md` §6.3 / D-021 |
| **`MixerParams.allocator_output` 冻结为 `"n_omega_squared"`** | 分配器输出 `n = ω²`、**不输出** `ω`；开方延后到 `core/motor`。该字段是 `mixer`↔`motor` 的**接口契约**，必须显式声明 | `mixer_model.md` §6.3.4 / D-022 |

---

## 5. 异常分类 ↔ 校验规则映射

`docs/parameter_management.md` §5 的规则编号被直接编码进异常类（`rule_ids`），
使失败信息能指回规范条款。

| 异常 | 规则 | 触发条件（Phase 2 实现） |
|---|---|---|
| `ParamMissingError` | V1 | 键缺失或值为 `null` |
| `ParamUnconfirmedError` | V2 | `meta.status != confirmed` |
| `ParamValueError` | V3 | `NaN` / `Inf` / 类型错误 |
| `ParamRangeError` | V4, V8, V9, V10 | `mass_kg > 0`、`k_T > 0`、`omega_max > omega_min ≥ 0`、`gravity_mps2 > 0`、指令上下界有序 |
| `ParamConsistencyError` | V5, V6, V7, V11, **V12, V13, V14** | 惯性矩阵对称正定、`rotor_count == len(rotors)`、转向符号满足相邻相反/对角相同、单位量级自洽、`com_offset_body_m` 必须为 0、`first_order_time_constant_s` 必须为 0、物理/数值键空间不得重叠 |

### 5.1 裁决驱动的三条新规则（Phase 1 审核）

这三条把 Phase 1 的裁决变成**装载期硬错误**，使"参数与冻结理论不自洽"无法静默通过：

| 规则 | 内容 | 触发条件 | 决策 |
|---|---|---|---|
| **V12** | `com_offset_body_m` 必须全为 `0` | 任一非零 ⇒ `ParamConsistencyError` | AS-2 / D-019 |
| **V13** | `first_order_time_constant_s` 必须为 `0` | 非零 ⇒ `ParamConsistencyError`（否则状态须扩维到 `13+N`） | AS-1 / D-018 |
| **V14** | 物理/数值键空间不得重叠 | `quad_params.yaml` 含 `dt_*`/`integrator_*`/`random_seed`/… 或 `simulation_params.yaml` 含 `mass_*`/`inertia_*`/`gravity_*`/… ⇒ `ParamConsistencyError` | D-023（SEP-1…SEP-4） |

> **设计意图**：`null` 允许"尚未确认"，但**不允许"确认了却与理论矛盾"**。
> V12/V13 正是这条界线：数值可以待定，模型结构不能自相矛盾。

---

## 6. 与 13 维状态定义的一致性要求

`docs/theory/state_definition.md` 冻结了 **13 维状态**，其中**不含**旋翼转速。
由此产生一条对参数层的硬约束：

> **`motor.first_order_time_constant_s` 必须为 `0`。**

否则状态须扩维为 `13 + N`，与冻结定义冲突。

**Phase 1 审核已裁决（AS-1 / D-018）：采用准静态电机模型**，
`configs/quad_params.yaml` 中该值**已确认取 `0.0`**（CF-9），不再是 `null`。
对应校验 **V13** 属 `ParamConsistencyError`：

* `first_order_time_constant_s != 0` ⇒ 加载**直接报错**，不得告警后继续。

**同理（AS-2 / D-019）**：`body.com_offset_body_m` **已确认取 `[0,0,0]`**（CF-8），
由校验 **V12** 强制；非零值会使 `rigid_body_dynamics.md` 公式 D-11（质心形式）失效。

**执行机构接口（D-022）**：本层只负责把冻结的设计选择读成
`MixerParams.saturation_strategy == "SA-3"` 与 `MixerParams.allocator_output ==
"n_omega_squared"`；**不**在本层实现缩放或开方逻辑（属 `core/mixer` / `core/motor`）。

---

## 7. 尚未确定的问题 (Open Items)

| 编号 | 问题 | 影响 |
|---|---|---|
| **O-1（已解决）** | 装载器落盘位置 | ✅ Phase 1 定为 `core/params/` |
| **O-2（已解决）** | 数值方法配置的归属 | ✅ Phase 1 定为 `configs/simulation_params.yaml` |
| **O-3（已解决）** | 控制增益是否与物理参数同文件 | ✅ 保持同文件、独立 `control:` 分组 |
| **O-2b（已解决）** | 两文件的分离是否冻结 | ✅ **FROZEN**（D-023，判据 SEP-1…SEP-4，校验 V14） |
| **P-1** | `SimulationParams` 是否由同一 `ParamLoader` 提供 | 本骨架**暂定**同一模块导出两个函数；若负责人要求分离，需移动 |
| **P-2** | 参数对象是否需要"派生量视图"（如 `frame.rotor_positions`） | 当前按 C10 **不**提供，派生量在 `core/mixer/` |
| **P-3** | 控制增益是否用 `Mapping[str, float]` 之外的结构（PID 三分量） | 影响 `ControlParams` 形态，待 Phase 2 控制设计确认 |
| **P-4** | 越界信息（SA-3 缩放量、`n⁰_i < ω_min²` 标志）是否需要进入参数/输出契约 | ✅ **已裁决**（N-8 / D-024）：**不进入参数层**。饱和策略作为 `mixer.saturation_strategy` 入库；越界/失败信息属 `core/mixer` 的**输出契约**（`AllocationResult` / `AllocationFailure`，见 `mixer_model.md` §6.4） |

---

## 8. Phase 2 实现清单（供后续阶段使用，本阶段**不**执行）

1. 用 `yaml.safe_load` 解析（**禁止** `yaml.load` 全加载器）；
2. 逐组构造值对象，缺失即 `ParamMissingError`（C7：无默认值）；
3. 实现 V1–V11，一次收集全部违规；
4. 计算文件 SHA-256 填充 `ParamProvenance`；
5. 实现 `from_mapping()` 并复用同一校验函数（C8）；
6. 加入"参数污染"静态检查所需的元数据（`docs/parameter_management.md` §3）；
7. 为每条 V 规则与 C1–C10 契约编写 `tests/unit/` 测试。
