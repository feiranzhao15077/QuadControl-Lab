# gym-pybullet-drones 仿真架构分析

> **本文件性质**：**只做设计思想分析，不复制代码**。所有结论均标注证据来源（文件 + 符号）。
> 未标注来源的段落是本项目的**推论或建议**。
>
> **研究对象版本（钉住）**：`utiasDSL/gym-pybullet-drones`，`main` 分支，
> commit **`7ebad1ecabd2`**。该仓库很小（约 51 个文件），本文覆盖其中控制层与环境层的关键文件，
> 但不包含 `BaseAviary.py` 的物理实现细节（见 §8 证据局限）。
>
> **合规声明**：未引入第三方依赖，未修改 `core/`，未复制上游代码，
> `docs/reference_projects/` 内不含上游源码。

---

## 1. 总体分层：环境（物理）+ 控制（策略），两者松耦合

```
BaseAviary（抽象环境：物理步进 / 观测 / 动作空间 / 日志）
   ├── CtrlAviary      （控制用环境：动作 = 4 个电机 RPM）
   ├── HoverAviary / MultiHoverAviary / VelocityAviary （任务封装）
   └── BaseRLAviary → BetaAviary （强化学习用）

BaseControl（抽象控制器：computeControl）
   ├── DSLPIDControl   （级联 PID：位置 → 姿态 → RPM）
   ├── CTBRControl     （collective thrust + body rates）
   └── MRACControl     （模型参考自适应）
```

证据：`gym_pybullet_drones/envs/` 与 `gym_pybullet_drones/control/` 的文件清单
（`BaseAviary.py`、`CtrlAviary.py`、`HoverAviary.py`、`MultiHoverAviary.py`、`VelocityAviary.py`、
`BaseRLAviary.py`、`BetaAviary.py`；`BaseControl.py`、`DSLPIDControl.py`、`CTBRControl.py`、`MRACControl.py`）。

**设计要点：控制器不"住"在环境里。** 环境只负责"给定 RPM → 推进物理 → 给回观测"，
控制是外部对象。这样一个环境可以配任意控制器，一个控制器也可以跨环境复用。

> 与我们的对照：我们的 `core/*` 同样不知道"谁在调它"——`state_derivative` 是纯函数，
> 控制器是外部调用者。**这一点取向一致**。差别在于我们的边界是**物理量**
> （`T` 用 N、`τ` 用 N·m、`n = ω²`），而 gym-pybullet-drones 的默认边界是**电机 RPM**。

---

## 2. 控制数据流

### 2.1 环境的动作/观测契约

证据：`envs/CtrlAviary.py`

* **动作空间 = 4 个电机 RPM**，`spaces.Box(low=0, high=MAX_RPM)`（`_actionSpace`）；
* **观测空间 = 20 维**，`_observationSpace` 的注释把每一维写清楚了：

```
X  Y  Z | Q1 Q2 Q3 Q4 | R  P  Y | VX VY VZ | WX WY WZ | P0  P1  P2  P3
位置(3) | 四元数(4)   | 欧拉角(3)| 世界速度(3)| 角速度(3) | 电机转速(4)
```

* `_preprocessAction(action)` → `np.clip(action, 0, MAX_RPM)`（**在环境边界截断，无报告**）；
* `physics: Physics` 与 `pyb_freq`/`ctrl_freq` 均为构造参数；文档明确
  **`pyb_freq` 是 `ctrl_freq` 的整数倍**（物理步进频率 ≥ 控制频率）；
* 控制器可"不实现"的 RL 钩子 `_computeReward/_computeTerminated/_computeTruncated/_computeInfo`
  在 `CtrlAviary` 中返回哑值，并注释说明该类不用于强化学习。

### 2.2 控制器侧的数据流

证据：`control/BaseControl.py`

* 抽象方法 `computeControl(control_timestep, cur_pos, cur_quat, cur_vel, cur_ang_vel,
  target_pos, target_rpy=0, target_vel=0, target_rpy_rates=0)` —— **未实现则 `raise NotImplementedError`**；
* 适配器 `computeControlFromState(control_timestep, state, target_pos, ...)` 把 **20 维观测数组**
  切片后转调 `computeControl`：

| 观测切片 | 含义 |
|---|---|
| `state[0:3]` | 位置 |
| `state[3:7]` | 四元数 |
| `state[10:13]` | 世界系速度 |
| `state[13:16]` | 角速度 |

> **注意**：切片**跳过了** `state[7:10]`（欧拉角）与 `state[16:20]`（电机转速）。
> 也就是说，环境提供了欧拉角与转速，但 `computeControl` 的抽象签名**不暴露**它们——
> 这个签名就是该库对"控制器应当看到什么"的正式表态：**位置 + 四元数 + 速度 + 角速度**。

### 2.3 `DSLPIDControl` 的完整级联（本次调研最详细的实现样本）

证据：`control/DSLPIDControl.py`

```
computeControl(...)
   ├── _dslPIDPositionControl(...)  → (thrust, target_euler, pos_error)
   └── _dslPIDAttitudeControl(...)  → rpm（4 个偶数）
```

**位置环（`_dslPIDPositionControl`）**：

1. 位置误差 `pos_e = target_pos − cur_pos`，速度误差 `vel_e = target_vel − cur_vel`；
2. 积分项 `integral_pos_e += pos_e·dt`，然后 **硬编码截断**：整体 `±2`，`z` 轴 `±0.15`；
3. `target_thrust = P⊙pos_e + I⊙integral + D⊙vel_e + [0, 0, GRAVITY]`
   （**重力前馈**；注意 `GRAVITY = g·m` 是**重量**而非加速度，命名有歧义）；
4. **把期望推力投影到当前机体 z 轴**：`scalar_thrust = max(0, target_thrust · R[:,2])`
   —— 这正是我们公式 **D-4**（`T·R_wb[:,2]`）的同一投影；
5. 反解转速：`thrust = (sqrt(scalar_thrust/(4·KF)) − PWM2RPM_CONST)/PWM2RPM_SCALE`
   —— 与我们的 **M-19**（`ω = √(T/k_T)`）同构，且额外包含 **PWM↔RPM 的仿射映射**；
6. **由推力矢量构造期望姿态**：`target_z_ax = target_thrust/‖·‖`，
   用偏航指令构造 x 轴、`y = z × x`、`x = y × z` 组装旋转矩阵，
   再 `Rotation.from_matrix(...).as_euler('XYZ')` 转成**欧拉角**；若 `|euler| > π` 打印告警。

**姿态环（`_dslPIDAttitudeControl`）**：

1. 姿态误差用 SO(3) 形式：`rot_matrix_e = R_dᵀ·R − Rᵀ·R_d`，
   取 `rot_e = [e[2,1], e[0,2], e[1,0]]`（反对称部分）；
2. 微分项用**欧拉角差分**：`rpy_rates_e = target_rpy_rates − (cur_rpy − last_rpy)/dt`；
   文件 docstring **明确承认**："These are Euler-angle rates, not body angular rates (p, q, r)"，
   且 `cur_ang_vel` **当前未被使用**；
3. 积分项 `integral_rpy_e −= rot_e·dt`，硬编码截断 `±1500`（roll/pitch 收紧到 `±1`）；
4. `target_torques = −P⊙rot_e + D⊙rpy_rates_e + I⊙integral`，再 `clip(±3200)`；
5. `pwm = thrust + MIXER_MATRIX @ target_torques`，再 `clip(MIN_PWM, MAX_PWM)`；
6. 返回 `PWM2RPM_SCALE·pwm + PWM2RPM_CONST`。

**`MIXER_MATRIX` 是手写的常量矩阵**（CF2X 与 CF2P 各一份），元素为 `±0.5/±1`：

```python
# CF2X
[[-.5, -.5, -1],
 [-.5,  .5,  1],
 [ .5,  .5, -1],
 [ .5, -.5,  1]]
```

即：**在归一化单位下把"力矩"线性混合成电机指令**，几何/系数（`k_T`、`k_Q`、力臂）
被折进了控制器的单位里。

### 2.4 `CTBRControl`：另一种接口抽象

证据：`control/CTBRControl.py`

* `computeControl(...)` **返回 `norm_thrust, *body_rates`**；
* `norm_thrust = np.dot(tar_acc, rotate_vector([0, 0, 1], cur_quat))`
  —— 又是同一个"把期望加速度投影到机体 z 轴"的运算；
* 它不从 URDF 读 `m` 之外的物理量做分配，因为它根本不做分配：输出**归一化推力 + 机体角速率**。

---

## 3. 模块职责：controller / allocator / motor

| 职责 | 在该库中的位置 | 说明 |
|---|---|---|
| **controller** | `control/*.py`（Python，库外） | 完整级联；输出 RPM（或推力+角速率） |
| **allocator** | **不存在独立模块** | 分配被**内联进控制器**：`DSLPIDControl.MIXER_MATRIX` |
| **motor** | **不在控制层，而在环境** | 环境按 RPM 推进物理；`KF`/`KM` 来自 URDF |
| **physics** | `BaseAviary`（未通读） | 可选 6 种实现，见 §4 |

**这是与 PX4/我们最本质的结构差异**：

* PX4：controller / allocator / actuator 三层**各自独立成模块**，之间有正式话题契约；
* 我们：controller / mixer / motor 三层独立成包，有正式函数契约与冻结的数学（X-7、M-19）；
* gym-pybullet-drones：**只有"控制器"一层是真的模块**，分配被内联、电机模型在环境里。

> 对研究平台而言，内联分配的代价是**不可替换、不可单独验证**。
> 我们的 S-42（`mixer ∘ motor` 在 wrench 空间互逆）这类交叉验证，
> 在这个结构里没有天然的落脚点——这正是我们坚持分层并冻结数学的收益。

---

## 4. 物理/环境层的可替换设计

证据：`utils/enums.py`

```python
class Physics(Enum):
    PYB = "pyb"                         # Base PyBullet physics update
    DYN = "dyn"                         # Explicit dynamics model
    PYB_GND = "pyb_gnd"                 # + ground effect
    PYB_DRAG = "pyb_drag"               # + drag
    PYB_DW = "pyb_dw"                   # + downwash
    PYB_GND_DRAG_DW = "pyb_gnd_drag_dw" # 三者全开
```

* **物理后端可由枚举切换**，并且**同时提供"黑盒刚体引擎"与"显式动力学模型"两种路线**
  （`PYB` vs `DYN`）；
* `DroneModel` 同时支持 **X 配置（CF2X）与 + 配置（CF2P）**，以及一个 RACE 机型；
* 附加效应被拆成可独立开关的开关（地面效应 / 阻力 / 下洗），而不是硬编码在动力学里。

> **这是值得借鉴的"效应分级"思想**：把未建模效应做成**显式可开关的模块**，
> 而不是改动力学方程。我们 `assumption.md` 的 A-05（v1 无气动）与未来扩展
> E-01/E-06 正是同一思路，但他们的**开关粒度更细**。

---

## 5. 参数管理方式（本次对比中最弱的一环）

### 5.1 物理参数：来自 URDF 资产

证据：`control/BaseControl.py` 的 `_getURDFParameter(parameter_name)`

它用 `xml.etree.ElementTree` 解析 `assets/<model>.urdf`，按**硬编码的 XML 下标**取值：

| 读取的键 | 来源位置 |
|---|---|
| `m`（质量） | `URDF_TREE[1][0][1].attrib['value']` |
| `ixx` / `iyy` / `izz` | `URDF_TREE[1][0][2].attrib[...]` |
| `arm`, `thrust2weight`, `kf`, `km`, `max_speed_kmh`, `gnd_eff_coeff`, `prop_radius`, `drag_coeff_xy`, `drag_coeff_z`, `dw_coeff_1/2/3` | `URDF_TREE[0].attrib[...]` |
| `length`, `radius`, `collision_z_offset` | 更深层的几何节点 |

**观察**：

1. **车辆定义文件混合了三类量**：刚体（`m`, `ixx..`）、执行机构（`kf`, `km`, `arm`,
   `prop_radius`）、气动/效应（`drag_coeff_*`, `dw_coeff_*`, `gnd_eff_coeff`），
   外加一个**比值** `thrust2weight`。
2. `thrust2weight` 是**派生量的冗余存储**——它可以由 `kf · MAX_RPM² · 4 / (m·g)` 推出。
   冗余存储意味着**三者可能互相矛盾**，而这种矛盾不会被任何检查发现。
   我们的 `parameter_management.md` §6 明确规定"派生量不存储"，就是为了消灭这一风险。
3. **按 XML 下标取值**（`URDF_TREE[1][0][1]`）对文件结构变化极其脆弱：
   一旦 URDF 层级调整，取到的可能仍是"某个 float"，但**不再是质量**——一个典型的静默错误。

### 5.2 控制增益：硬编码在 Python 里

证据：`control/DSLPIDControl.py.__init__`

```python
self.P_COEFF_FOR = np.array([.4, .4, 1.25])
self.I_COEFF_FOR = np.array([.05, .05, .05])
self.D_COEFF_FOR = np.array([.2, .2, .5])
self.P_COEFF_TOR = np.array([70000., 70000., 60000.])
self.I_COEFF_TOR = np.array([.0, .0, 500.])
self.D_COEFF_TOR = np.array([20000., 20000., 12000.])
self.PWM2RPM_SCALE = 0.2685
self.PWM2RPM_CONST = 4070.3
self.MIN_PWM = 20000
self.MAX_PWM = 65535
```

* **无单位、无来源、无上下限**；力矩增益（`70000`）量纲不明（显然是 PWM 单位下的经验值）；
* 唯一的外部可写入口是 `setPIDCoefficients(...)`，且它先检查
  `ATTR_LIST = ['P_COEFF_FOR', ..., 'D_COEFF_TOR']` 是否存在，否则 **`print(...)` + `exit()`**；
* 于是**同一架飞行器的"参数"分散在两处**：物理量在 URDF，控制参数在代码字面量。
  这正好是我们 `parameter_management.md` 要消灭的"双来源"。

> **对照**：我们把**物理参数**与**数值方法参数**分文件冻结（D-011/D-023），
> 把**控制增益**放在同一物理文件的 `control:` 分组下，并规定"代码中不得出现
> mass / inertia / arm length / motor coefficient / gravity 的字面量"（§3 禁止清单）。
> gym-pybullet-drones 的写法正好落在我们明令禁止的反模式清单上。

---

## 6. 状态估计与控制器接口

* **没有状态估计**：控制器直接使用环境给出的**真值观测**（`_computeObs` →
  `_getDroneStateVector`）。这是典型的仿真研究平台做法。
* 也就是说，该库的全部控制器结果都建立在**理想状态反馈**之上。

> **与我们的关系**：我们的假设 **A-12**（理想状态反馈，Phase 5 之前）与之完全一致，
> 且我们已在 `assumption.md` §5 规定：引用任何闭环结论**必须声明**这一点。
> 该库并未在文档中强调这一前提——**这恰是我们比它更严格的地方**，也是我们在
> 导师申请材料中必须坚持声明的点。

* **观测里含欧拉角**（`state[7:10]`），而控制器确实使用了它（`cur_rpy`）。
  这使闭环暴露在 `θ = ±π/2` 的万向节锁附近——我们的冻结约定
  （`coordinate_system.md` §4/§7：欧拉角**仅作派生输出**）
  从设计上排除了这条路径。

---

## 7. 哪些设计适合 QuadControl Lab

| 编号 | 设计 | 采纳方式 |
|---|---|---|
| **A-09** | **环境只做"动作→物理→观测"，控制器在外部松耦合** | 与我们的分层一致；Phase 6 在 `experiments/` + `simulation/` 落地时照此组织，**控制器不进入仿真内核** |
| **A-10** | **物理后端可替换（黑盒引擎 vs 显式动力学）** | 概念采纳：我们的 `simulation/integrator` 与显式 `core/dynamics` 就是"显式动力学"路线；将来若接入外部引擎，应保持同一状态契约（13 维） |
| **A-11** | **未建模效应拆成可独立开关的模块**（地面效应 / 阻力 / 下洗各自开关） | 采纳其**粒度**思想：我们的 E-01/E-06 扩展应各自独立可开关，而非改方程 |
| **A-12** | **`computeControl` 的抽象签名只暴露必要状态**（位置+四元数+速度+角速度，不含欧拉角与转速） | 采纳为**接口设计原则**：控制器接口应显式列出它能看到什么，多余的不给 |
| **A-13** | **传感器采样与控制频率分离**（`pyb_freq` 为 `ctrl_freq` 整数倍） | 与我们已经冻结的 `dt_physics_s` / `control_rate_hz` 一致，且它用"整数倍"约束保证对齐——**我们可以把这条加进 `simulation_params.yaml` 的校验** |
| **A-14** | **任务封装分层**（`CtrlAviary` → `HoverAviary`/`VelocityAviary`） | Phase 6 参考：场景（悬停/轨迹）应作为环境子类或配置，而非 if-else |

---

## 8. 哪些设计**不**采用（及原因）

| 编号 | 不采用 | 原因 |
|---|---|---|
| **N-11** | **手写混控矩阵常量**（`MIXER_MATRIX`） | 我们的 `parameter_management.md` §6 **明文禁止**手工填写混控矩阵；我们的 A 由几何 + `k_T`/`k_Q` **派生**（公式 X-7），且已数值验证与解析形式一致。手写矩阵无法随 `arm_length` 变化，几何一改就错 |
| **N-12** | **控制增益硬编码为无量纲字面量** | 违反我们的禁止硬编码清单；且 `70000` 这类增益量纲不明，无法判断是 N·m 还是 PWM 计数 |
| **N-13** | **物理参数从 URDF 按 XML 下标读取** | ① 结构一变即静默取错值；② 与代码内的增益构成双来源；③ 无法做参数校验（V1–V14） |
| **N-14** | **冗余存储派生量（`thrust2weight`）** | 派生量可能与 `kf`/`MAX_RPM`/`m` 矛盾而无任何检查。我们规定派生量一律计算（`parameter_management.md` §6） |
| **N-15** | **在环境边界 `np.clip` 动作**（`_preprocessAction`） | 与我们的 FB-1/FP-2 冲突：截断不报告、不缩放，`achieved_wrench` 无从得知 |
| **N-16** | **控制器内部做姿态的欧拉角往返**（`target_euler` → `Rotation.from_euler('XYZ')`） | 重新引入万向节锁，并**丢弃**了四元数表示的全部好处。我们要求姿态误差用四元数/SO(3) 表达（PX4 `AttitudeControl` 即如此） |
| **N-17** | **微分项用欧拉角差分代替机体角速度** | 该库自己在 docstring 里承认这是欧拉角速率而非 `(p,q,r)`，并因此**放着 `cur_ang_vel` 不用**。我们拥有精确的 `ω_b`（S-1），没有理由退让 |
| **N-18** | **积分限幅代替抗积分饱和**（硬编码 `±1500`/`±2`） | 与分配器状态无关的固定限幅无法区分"暂时饱和"与"长期饱和"。应采用 PX4 式**由分配器回馈驱动的 anti-windup**（我们 D-028 已冻结该要求） |
| **N-19** | **错误处理用 `print + exit()`** | 直接终止进程。我们的失败必须是**类型化异常**或**结构化返回值**（`AllocationFailure`），且禁止自动终止实验（NF-3 / D-028） |
| **N-20** | **为强化学习引入 `gymnasium` 依赖** | 我们明确"不引入第三方依赖"，且 RL 不在本项目目标内 |
| **N-21** | **支持 + 配置（CF2P）** | 我们的机架冻结为 **X（CF-1 / D-013）**，且 `FrameLayout` 枚举**只有 `X` 一个成员**——新增布局必须是显式的破坏性变更 |

---

## 9. 证据局限（诚实声明）

1. **未通读 `BaseAviary.py`**（该库最大的文件）。因此本文：
   * **不**描述 PyBullet 具体如何积分刚体动力学；
   * **不**描述 `DYN`（显式动力学模型）的具体方程；
   * **不**描述地面效应 / 阻力 / 下洗的建模形式；
   * **不**描述 `_getDroneStateVector` 的内部实现。
   上述四项需要另行分析才能做出任何判断。
2. `MRACControl.py` 与 `utils/Logger.py`、`utils/utils.py` 未读，本文不对其内容作断言。
3. 结论基于 commit `7ebad1ecabd2` 快照；引用时请连同该 SHA 一起引用。
