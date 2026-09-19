# 参数管理规范 (Parameter Management)

> **状态: FROZEN (Phase 0 冻结)** — 规范本身已冻结；装载器的**实现**属于 Phase 1。

## 1. 目的

消除"同一物理量在不同文件里各写一遍"这一仿真项目的头号错误来源。本规范规定：

1. 所有物理参数的**唯一来源**；
2. 代码中**禁止出现**的常量清单；
3. 参数的**装载契约**（接口，非实现）；
4. 参数的**校验规则**与不可变性；
5. 参数**变更流程**与溯源 (provenance) 要求。

---

## 2. 单一来源原则 (Single Source of Truth)

**唯一权威来源: `configs/quad_params.yaml`**

* 该文件是**唯一**允许出现物理常量数值的地方。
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
| 旋翼位置 | `frame.rotors[i].position_body_m` |
| 旋翼自转方向 | `frame.rotors[i].spin` |
| 电机推力系数 | `motor.thrust_coefficient_kT_N_per_radps2` |
| 电机反扭矩系数 | `motor.torque_coefficient_kQ_Nm_per_radps2` |
| 电机时间常数 / 转速限幅 | `motor.first_order_time_constant_s`, `motor.omega_{min,max}_radps` |
| **重力加速度** | `environment.gravity_mps2` |
| 空气密度 | `environment.air_density_kgpm3` |
| 混控矩阵 | `mixer.mixing_matrix`（**派生量**，见 §6） |
| 控制增益与限幅 | `control.*` |

### 违规检测（Phase 1 落地）

* `tests/unit/` 中建立"参数污染"静态检查：扫描源码中的浮点字面量，与 YAML 中
  已确认数值比对，命中即失败。
* Code review 检查项：新增物理常量必须同时给出 YAML 路径。
* CI（Phase 1 引入）在每次提交运行该检查。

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
  schema_version: "2.0.0"   # 破坏性键/单位变更必须提升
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
| V6 | `arm_length_m > 0`；每个 `rotors[i].position_body_m` 模长与 `arm_length_m` 一致（容差内）。 |
| V7 | `spin ∈ {+1, -1}`；四个 `spin` 之和为 0（力矩配平的必要条件）。 |
| V8 | `kT > 0`, `kQ > 0`, `omega_max > omega_min ≥ 0`。 |
| V9 | `gravity_mps2 > 0`；世界系重力矢量按 `[0, 0, -g]` 构造。 |
| V10 | `command_lower_bound < command_upper_bound`。 |
| V11 | 单位一致性：键后缀与数值量级一致（如 `_kg` 值不应为 `1e6` 量级）。 |

> V5/V6/V7 同时是 `tests/unit/` 的参数一致性测试用例来源。

---

## 6. 独立参数 vs 派生量

**原则：只存储无法推导的量；一切可推导的量必须由代码计算。**

| 类别 | 例子 | 处理方式 |
|---|---|---|
| 独立参数（存储） | `mass_kg`, `inertia_kgm2.*`, `kT`, `kQ`, `arm_length_m`, `gravity_mps2` | 写在 YAML |
| 派生量（**不存储**，计算得到） | 混控矩阵、悬停转速、悬停油门、总推力上限、几何中心 | 由 `mixer` / `motor` 模块从独立参数导出 |
| 设计选择（存储，需确认） | `frame.layout`, `rotors[i].spin`, `allocation_method` | 写在 YAML，且 `status` 未确认前不得使用 |

* `mixer.mixing_matrix` 在 YAML 中**保留键位但必须为 `null`**，用途只是声明
  "不允许手工填写混控矩阵"。
* 派生量的计算必须有独立单元测试（例如：悬停转速代入电机模型后总推力恰好等于
  `m·g`）。

---

## 7. 装载契约 (Load Contract) — 接口定义，Phase 1 实现

> 以下为**接口契约草案**，实现位置与命名待负责人确认（见 `docs/architecture.md`
> 开放问题 O-1）。任何代码在 Phase 1 之前不得实现它。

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

## 10. 待确认事项（Phase 0 遗留）

* **O-1** 参数装载器的落盘位置与包名（`core/params/` 尚未在目录结构中定义）。
* **O-2** 仿真/数值方法配置（积分器类型、步长、容差）是否另建
  `configs/sim_params.yaml`，还是继续放在 `quad_params.yaml`。当前 YAML **不含**
  数值方法参数，以免与物理参数混淆。
* **O-3** 控制增益是否与物理参数同文件（当前同文件、独立 `control:` 分组）。
* **O-4** `frame.rotors` 的 `id` 编号规则与 `layout` 取值需要在 Phase 1 由负责人冻结。
