# 参数管理规范 (Parameter Management)

> **状态: FROZEN (Phase 0 冻结规范 / Phase 1 更新)**
> 规范本身已冻结。装载器的**实现**属于 Phase 2；Phase 1 只交付**接口设计**
> （`core/params/README.md`）与**接口骨架**（`core/params/schema.py`，实现留空）。
> **规范性契约文本以 `core/params/README.md` 为准**，本文为规范总纲。

## 1. 目的

消除"同一物理量在不同文件里各写一遍"这一仿真项目的头号错误来源。本规范规定：

1. 所有物理参数的**唯一来源**；
2. 代码中**禁止出现**的常量清单；
3. 参数的**装载契约**（接口，非实现）；
4. 参数的**校验规则**与不可变性；
5. 参数**变更流程**与溯源 (provenance) 要求。

---

## 2. 单一来源原则 (Single Source of Truth)

**两个权威来源，按性质分文件 —— FROZEN（Phase 1 审核裁决 D-023）**

> 本裁决把"物理参数与仿真参数分离"从工程约定升格为**冻结的架构约束**：
> 两文件**不得合并**，其键空间**不得重叠**（`meta` 分组除外，两侧各有一份元信息），
> 且分离必须在装载器中被强制校验（规则 V14）。

| 文件 | 内容 | 状态 |
|---|---|---|
| `configs/quad_params.yaml` | **物理参数**（质量、惯量、几何、电机系数、重力、增益） | schema `2.1.0`，`unconfirmed`（数值待确认） |
| `configs/simulation_params.yaml` | **数值方法参数**（步长、积分器、种子、日志） | schema `1.0.0`，`provisional` |

**为什么必须分开**：步长不是飞行器的属性。混在一个文件里会导致无法区分"模型变了"
与"求解器变了"，并且一次数值调整就可能悄悄使已录制的物理基线失效。

**冻结的四条判据（违反任意一条即为架构违规）：**

| 编号 | 判据 |
|---|---|
| **SEP-1** | 物理量**只**允许出现在 `quad_params.yaml`；数值方法量**只**允许出现在 `simulation_params.yaml`。**交叉出现即为违规**（V14）。 |
| **SEP-2** | 两文件的 `meta.schema_version` 各自独立演进；修改其一**不得**要求修改另一个。 |
| **SEP-3** | 实验记录必须同时记录**两个文件的哈希**（只记一个视为不可复现）。 |
| **SEP-4** | 任何"把步长/积分器/种子写进 `quad_params.yaml`"或"把质量/惯量/k_T 写进 `simulation_params.yaml`"的改动，必须先走 ADR 并提升相应 `schema_version`。 |

* 任何模块需要物理量时，只能通过**统一的参数装载接口**获取。
* 不允许存在"代码内置默认值 + YAML 覆盖"的双来源模式：`null` 即**错误**，
  不得回退到默认值（见 §5 规则 V1）。
* 测试、实验脚本、绘图脚本同样必须从该文件读取参数；**禁止**在测试中写入
  魔法数字 (magic number) 来代表物理量。

### 允许的例外（白名单）

| 例外 | 说明 |
|---|---|
| 纯数学常量 | `0.0`, `1.0`, `0.5`, `π` 等无量纲数学因子 |
| 数组维度 / 索引 | `4` 个旋翼的循环上界若由配置长度派生则允许；硬写 `4` 不允许 |
| 格式常量 | 浮点格式化精度、日志字段名等 |
| 测试容差 | 容差是**数值方法**参数而非物理参数，必须集中定义、不得散落 |

> 若你认为某个量"应该"属于白名单，先提给负责人确认，不要自行决定。

---

## 3. 禁止硬编码清单（强制）

以下物理量**在代码中出现字面数值即为违规**。本清单至少包含：

| 物理量 | YAML 路径 |
|---|---|
| 质量 | `body.mass_kg` |
| 转动惯量 | `body.inertia_kgm2.{Ixx,Iyy,Izz}` |
| 惯性积 | `body.inertia_products_kgm2.*` |
| 质心偏移 | `body.com_offset_body_m.*` |
| 轴距 / 力臂 | `frame.arm_length_m` |
| 旋翼位置 | `frame.rotors[i].position_body_m` —— **Phase 1 起改为派生量**，键已移除（D-015） |
| 旋翼自转方向 | `frame.rotors[i].spin` |
| 电机推力系数 | `motor.thrust_coefficient_kT_N_per_radps2` |
| 电机反扭矩系数 | `motor.torque_coefficient_kQ_Nm_per_radps2` |
| 电机时间常数 / 转速限幅 | `motor.first_order_time_constant_s`, `motor.omega_{min,max}_radps` |
| **重力加速度** | `environment.gravity_mps2` |
| 空气密度 | `environment.air_density_kgpm3` |
| 混控矩阵 | `mixer.mixing_matrix`（**派生量**，见 §6） |
| 控制增益与限幅 | `control.*` |

### 违规检测（Phase 2 落地）

* `tests/unit/` 中建立"参数污染"静态检查：扫描源码中的浮点字面量，与 YAML 中
  已确认数值比对，命中即失败。
* Code review 检查项：新增物理常量必须同时给出 YAML 路径。
* CI（Phase 2 引入，见 `docs/architecture.md` O-10）在每次提交运行该检查。

---

## 4. 文件格式与命名规范

### 4.1 单位策略
* 全平台统一 **SI**，且**单位后缀写进键名**：
  `_kg`, `_m`, `_s`, `_rad`, `_radps`, `_radps2`, `_N`, `_Nm`, `_kgm2`, `_kgpm3`,
  `_mps`, `_mps2`。
* 角度一律 **弧度**。禁止 `_deg` 后缀的键（除非将来显式引入换算层并获批准）。
* 键名中的 **frame 后缀**: `_body`, `_world`（如 `com_offset_body_m`、
  `wind_velocity_world_mps`）。**没有后缀的键视为无效设计**。

### 4.2 版本与溯源
```yaml
meta:
  schema_version: "2.1.0"   # 破坏性键/单位变更必须提升；Phase 1 冻结了 frame 组
  status: unconfirmed       # unconfirmed | confirmed
  confirmed_by: null        # 批准人
  confirmed_at: null        # ISO-8601 日期
```
* 任何被引用的参数值必须处于 `status: confirmed`，否则仿真与实验**不得**运行。

### 4.3 分组结构（已冻结）
`meta` / `body` / `frame` / `motor` / `mixer` / `environment` / `estimation` / `control`

---

## 5. 校验规则 (Validation Rules)

装载器必须执行以下校验，且**失败即抛出错误**（不得告警后继续）：

| 编号 | 规则 |
|---|---|
| V1 | `null` 值 → 硬错误。缺失键与 `null` 等价。 |
| V2 | `meta.status != confirmed` → 硬错误（仿真入口处检查）。 |
| V3 | 所有标量必须为有限实数（禁止 `NaN` / `Inf`）。 |
| V4 | `mass_kg > 0`。 |
| V5 | 惯性矩阵对称正定：`Ixx, Iyy, Izz > 0`，且满足三角不等式 `Ixx + Iyy ≥ Izz`（及其轮换）——仅对主惯量成立时校验。 |
| V6 | `arm_length_m > 0`；`rotor_count == len(rotors)`；`rotor_count == 4`（X 布局，`docs/theory/mixer_model.md` §2）；旋翼位置由 `arm_length_m` 与布局派生，**不参与校验**（D-015）。 |
| V7 | `spin ∈ {+1, -1}`；相邻旋翼转向相反（`s_i·s_{i+1} = -1`）；对角旋翼转向相同（`docs/theory/mixer_model.md` §2.2）。此规则**取代** Phase 0 的"四个 `spin` 之和为 0"（后者仅对特定编号顺序成立，不是通用判据）。 |
| V8 | `kT > 0`, `kQ > 0`, `omega_max > omega_min ≥ 0`。 |
| V9 | `gravity_mps2 > 0`；世界系重力矢量按 `[0, 0, -g]` 构造。 |
| V10 | `command_lower_bound < command_upper_bound`。 |
| V11 | 单位一致性：键后缀与数值量级一致（如 `_kg` 值不应为 `1e6` 量级）。 |
| V12 | **`com_offset_body_m` 必须全为 `0`**。非零值与 `rigid_body_dynamics.md` 公式 D-11（质心形式 Euler 方程）不兼容，属静默错误组合；若将来需要非零偏移，必须先重推动力学并走 ADR（裁决 AS-2 / A-02）。 |
| V13 | **`first_order_time_constant_s` 必须为 `0`**。非零值要求状态扩维为 `13 + N`，与冻结的 13 维状态定义冲突（裁决 AS-1 / A-06 / A-09）。 |
| V14 | **文件分离校验**：`quad_params.yaml` 不得含数值方法键（`dt_*`, `integrator_*`, `random_seed`, `float_dtype`, `log_*` 等）；`simulation_params.yaml` 不得含物理量键（`mass_*`, `inertia_*`, `gravity_*`, `*_coefficient_*`, `arm_length_*`, `omega_*` 等）。见 §2 判据 SEP-1…SEP-4。 |
| V15 | **限幅必须在下层能力之内**（Phase 4-4 / D-060，`control.altitude`）：`a_max_up_mps2 ≤ max_thrust_N / m − g`。该值是外环的**指令整形**上界；若超过`max_thrust_N / m − g`，它在任何周期都会立即饱和，从而**永远不能作为"指令形状"生效**，退化为一个永久钳位——即 CL-5「限幅必须有意义」从"必须为正"推广到"必须可达"。`max_thrust_N` 为 `null` 时跳过（CL-1：未配置不等于错误）。`g` 取 `environment.gravity_mps2`，不得使用硬编码常量。 |

> V5/V6/V7 与 V12/V13/V14 同时是 `tests/unit/` 的参数一致性测试用例来源。
> 其中 **V12/V13 是"裁决驱动的校验"**：它们把 Phase 1 的三项裁决
> （AS-1 准静态电机、AS-2 质心重合、AS-3 执行机构限幅）变成**装载期硬错误**，
> 使"参数与理论不自洽"无法以静默方式通过。
>
> **V15 是跨组校验**：它同时需要 `body.mass_kg`、`environment.gravity_mps2`、
> `control.limits.max_thrust_N` 与 `control.altitude.a_max_up_mps2`，
> 因此**无法**放在任何单一组的读取器中，只能作为装载器的组间检查。

---

## 6. 独立参数 vs 派生量

**原则：只存储无法推导的量；一切可推导的量必须由代码计算。**

| 类别 | 例子 | 处理方式 |
|---|---|---|
| 独立参数（存储） | `mass_kg`, `inertia_kgm2.*`, `kT`, `kQ`, `arm_length_m`, `gravity_mps2` | 写在 YAML |
| 派生量（**不存储**，计算得到） | **旋翼位置 `r_i`**、混控矩阵 `A`、`A⁻¹`、悬停转速、悬停油门、总推力上限、推重比 | 由 `core/mixer` / `core/motor` 从独立参数导出 |
| 设计选择（存储，已确认） | `frame.layout`, `frame.rotors[i].spin`, `mixer.allocation_method` | 写在 YAML；Phase 1 已确认（CF-1…CF-4） |

* 旋翼位置在 YAML 中的键**已移除**（D-015）：布局冻结为 X 后
  `r_i = a·[±1,±1,0]`、`a = L/√2` 完全由 `arm_length_m` 决定
  （`docs/theory/mixer_model.md` 公式 X-3/X-4），同时存储即构成双数据源。
* `mixer.mixing_matrix` 在 YAML 中**保留键位但必须为 `null`**，用途只是声明
  "不允许手工填写混控矩阵"。
* 派生量的计算必须有独立单元测试（例如：悬停转速代入电机模型后总推力恰好等于
  `m·g`；`mixer ∘ motor` 在 wrench 空间互逆，验证条目 S-42）。

---

## 7. 装载契约 (Load Contract) — 接口已冻结，实现属 Phase 2

> **接口设计的规范性文本位于 [`core/params/README.md`](../core/params/README.md)**，
> 接口骨架位于 `core/params/schema.py`（`core/params/`，决策 D-010）。
> Phase 1 **只冻结接口**：所有公开调用抛 `NotImplementedError`，
> **不含** YAML 解析与校验实现。本节为语义要求的规范总纲（契约编号 C1–C10 见该文件）。

**语义要求：**

1. **唯一入口**：全平台只有一个装载函数，返回**只读**参数对象。
2. **只读性**：返回结构不可变（如冻结的 dataclass / MappingProxy），防止运行期
   被控制器篡改，从而保证实验可复现。
3. **无全局状态**：不得使用模块级可变全局缓存；显式传递参数对象，
   使单元测试可注入临时参数集。
4. **显式单位**：返回对象字段名保留单位后缀，避免"这个数到底是不是弧度"的歧义。
5. **校验前置**：装载时完成 §5 全部校验，一次失败给出**全部**违规项而非仅第一条。
6. **溯源信息**：返回对象携带 `source_path`、`schema_version`、文件内容哈希，
   以便实验结果能追溯到确切的参数版本。
7. **禁止默认值**：任何形式的 `dict.get(key, default)` 都不允许用于物理参数。
8. **测试注入**：允许从内存字典构造参数对象（供测试使用），但必须走同一套校验。

**注：** 实现 `gravity_mps2` 这类常量时，唯一允许的出现方式是"从参数对象读取"。
若为了实现方便在模块顶部写 `G = 9.81`，即为违规。

---

## 8. 变更流程

1. 提出变更（新增键 / 修改数值 / 修改单位）。
2. 负责人确认，并说明依据（实测、datasheet、文献、设计选择）。
3. 更新 `configs/quad_params.yaml`，填写 `meta.confirmed_by` / `confirmed_at`。
4. 若为**破坏性**变更（改名、改单位、改语义），提升 `meta.schema_version`，
   并在 `docs/architecture.md` 决策记录中新增一条 ADR。
5. 变更参数值后必须重跑受影响的范围：
   * 物理参数 → `tests/physics/` + `tests/regression/` 全部基线需重新录制；
   * 控制增益 → 对应闭环实验的重录。
6. commit message 必须注明变更的键路径。

---

## 9. 反模式清单（Anti-patterns）

| 反模式 | 后果 | 正确做法 |
|---|---|---|
| 模块顶部写 `MASS = 1.0` | 单源原则失效，实验不可复现 | 从参数对象读取 |
| `params.get('mass_kg', 1.0)` | 静默使用假参数 | 缺失即报错 |
| 测试里直接写 `m = 1.2` | 测试与配置脱节，参数变更不再被验证 | 测试从 YAML 读取 |
| 手工填写混控矩阵 | 几何与混控不一致，出现隐性配平误差 | 由几何 + 系数推导 |
| 控制器内部缓存参数副本 | 运行期改动导致不可复现 | 每次从只读对象读取 |
| 用 `_deg` 与 `_rad` 混用 | 静默 57.3 倍错误 | 全平台弧度 |
| 用"代码默认 + YAML 覆盖" | 双来源 | 单源 + `null` 报错 |

---

## 10. 待确认事项

### 10.1 Phase 1 已解决

| ID | 问题 | 结论 |
|---|---|---|
| **O-1** | 参数装载器的落盘位置与包名 | **`core/params/`**（决策 D-010），接口骨架已交付 |
| **O-2** | 数值方法配置的归属 | **`configs/simulation_params.yaml`**，与物理参数分离（D-011） |
| **O-3** | 控制增益是否与物理参数同文件 | 保持同文件、独立 `control:` 分组（D-011） |
| **O-4** | `frame.rotors` 的 `id`/`layout`/`spin` 编号规则 | **已冻结**：X 布局；`0=FR,1=FL,2=RL,3=RR`；`spin=[-1,+1,-1,+1]`（D-013 / CF-1…CF-3） |
| **N-2** | `motor.first_order_time_constant_s` | ✅ 取 **`0.0`**（CF-9）；准静态裁决（AS-1 / D-018），校验 **V13** 强制 |
| **N-5** | `body.com_offset_body_m` 是否非零 | ✅ 取 **`[0,0,0]`**（CF-8）；质心裁决（AS-2 / D-019），校验 **V12** 强制 |
| **N-6** | `simulation_params.yaml` 的工程默认值定位 | ✅ **保留 baseline 标识**（N-6 / D-026）：`meta.status: baseline` + `meta.baseline_id`，改动即发布新 baseline |
| **N-10** | 旋翼位置是否存储 | ✅ **确认为 `arm_length_m` 派生量，不存储**（N-10 / D-025）；`rotors[i]` 只保留 `id` 与 `spin` |
| **O-2b** | 两文件分离是否冻结 | ✅ **FROZEN**（D-023）：判据 SEP-1…SEP-4，校验 **V14** 强制 |

### 10.2 仍需负责人裁决

| ID | 问题 | 现状 |
|---|---|---|
| **N-1** | **物理参数数值仍为 `null`** | **已裁决延后**至 **Phase 2 前配置阶段**（D-027）；在此之前仍是硬错误（V1） |
| **N-9** | `motor.omega_min_radps` / `omega_max_radps` | **已裁决延后**至同一配置阶段（D-027）。注意：SA-3 可行性盒 `[ω_min², ω_max²]` 依赖它们 |
| **P-1** | `SimulationParams` 是否由同一 `ParamLoader` 提供 | 当前骨架暂定同一模块导出两个函数 |
| **P-2** | 参数对象是否需要"派生量视图" | 当前按契约 C10 **不**提供 |
| **P-3** | 控制增益的结构形式（PID 三分量） | 待 Phase 2 控制设计确认后定 |
| **P-4** | `AllocationFailure` 是否需要参数层参与（例如策略枚举入库） | 当前**不参与**：饱和策略已作为 `mixer.saturation_strategy` 入库，失败对象属 `core/mixer` 的输出契约（D-024） |
