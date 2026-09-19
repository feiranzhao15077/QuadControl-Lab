# QuadControl Lab v2.0

> 一个基于**物理建模 → 动力学仿真 → 闭环控制验证**的四旋翼飞行控制研究平台。
>
> **当前阶段：Phase 0 — Architecture Initialization（架构初始化，无任何可执行代码）**

---

## 项目简介

QuadControl Lab v2.0 从零重构一个面向**科研与验证**的四旋翼飞控研究平台。它关心的
不是"让飞机飞起来"，而是：

* 动力学模型是否**数学正确**、**符号无歧义**；
* 执行机构与控制器链路是否**守恒、互逆、可验证**；
* 控制律的性能是否由**可复现的实验数据**支撑，而不是几条好看的曲线。

因此本项目把"验证"当作第一等公民：每个模块都必须先写清数学关系、再设计测试、
最后才实现代码。

> **v2.0 是全新重构**：不复用旧 QuadControl 项目的代码。旧版仅作为经验参考，
> 不修改、不引用。

---

## 长期目标

| 编号 | 目标 | 计划阶段 |
|---|---|---|
| ① | 四旋翼刚体动力学模型 | Phase 1 |
| ② | 电机与混控模型 | Phase 2 |
| ③ | 姿态控制 | Phase 2 |
| ④ | 高度控制 | Phase 3 |
| ⑤ | 三维位置控制 | Phase 4 |
| ⑥ | 状态估计接口 | Phase 5 |
| ⑦ | 自动化验证体系 | 贯穿各阶段，Phase 6 收口 |

### 最终用途

* 科研作品展示
* GitHub 开源展示
* 导师申请材料

---

## 技术路线

```
Phase 0  架构初始化        ✅ 当前：目录 / 坐标冻结 / 参数规范 / 架构与验证文档
   │
Phase 1  物理内核          core/state · core/dynamics + 数学与对称性验证
   │                      门禁：悬停平衡、自由落体、矩阵/四元数恒等式
   │
Phase 2  执行机构 + 内环    core/motor · core/mixer · controllers/rate · controllers/attitude
   │                      门禁：分配↔电机互逆、速率/姿态阶跃
   │
Phase 3  高度环            controllers/altitude（归属待确认，见开放问题 O-5）
   │
Phase 4  三维位置环        controllers/position 级联
   │
Phase 5  状态估计接口      估计器协议 + 理想直通实现
   │
Phase 6  验证与实验        场景库 · 鲁棒性/蒙特卡洛 · 回归基线 · 图表与材料
```

**方法学约束（贯穿全阶段）**：先数学 → 再测试 → 后实现。详见
`docs/validation_plan.md`。

---

## 当前阶段说明（Phase 0）

### 本阶段**已完成**

* 冻结的目录结构（含空目录占位）；
* **坐标系统冻结**：World = ENU，Body = FLU，右手系，Hamilton 四元数
  `[w,x,y,z]`（body→world），`R_wb` 方向显式化 → `docs/coordinate_system.md`；
* **参数管理规范**：唯一来源 `configs/quad_params.yaml`，禁止硬编码，`null` 即报错
  → `docs/parameter_management.md`；
* **系统架构**：分层、模块职责、依赖规则、数据流、ADR 决策记录
  → `docs/architecture.md`；
* **验证计划**：数学验证 / 物理对称性 / 单元测试 / 闭环实验四支柱
  → `docs/validation_plan.md`；
* 首次 Git commit。

### 本阶段**明确不做**（按任务书要求）

* ❌ 动力学代码
* ❌ 控制算法 / PID
* ❌ 实验程序
* ❌ 任何 `__init__.py` 或可执行模块
* ❌ 任何未经负责人确认的物理参数数值

> 因此 `configs/quad_params.yaml` 中**所有物理数值均为 `null`**。这是刻意的：
> schema、键名、单位、坐标系已冻结，具体数值由项目负责人确认后填写。

### 运行说明

**当前仓库没有任何可运行代码**，无法执行仿真或测试。请勿尝试运行；
`tests/`、`core/`、`controllers/`、`simulation/`、`experiments/` 下的目录
目前仅由 `.gitkeep` 占位。可运行入口将在 Phase 1 引入。

---

## 仓库结构

```
QuadControl-Lab-v2/
├── README.md
├── .gitignore
├── configs/
│   └── quad_params.yaml          # 唯一物理参数来源（数值待负责人确认）
├── docs/
│   ├── architecture.md           # 系统架构 / 模块关系 / 数据流 / ADR
│   ├── coordinate_system.md      # ENU+FLU、四元数、旋转矩阵方向（冻结）
│   ├── parameter_management.md   # 单源管理与禁止硬编码规范
│   └── validation_plan.md        # 数学/对称性/单元/闭环验证计划
├── core/                         # 物理内核（Phase 1–2）
│   ├── state/                    # 状态容器、坐标系变换、估计接口
│   ├── dynamics/                 # 刚体动力学
│   ├── motor/                    # 电机 + 桨模型
│   └── mixer/                    # 控制分配
├── controllers/                  # 控制律（Phase 2–4）
│   ├── attitude/                 # 姿态环
│   ├── rate/                     # 角速率环
│   └── position/                 # 三维位置环
├── simulation/                   # 仿真运行层（Phase 1）
│   ├── integrator/               # 积分器
│   └── environment/              # 重力、风、扰动、噪声
├── experiments/                  # 实验编排与指标（Phase 6）
├── tests/
│   ├── unit/                     # 单元与数学原语
│   ├── physics/                  # 物理不变量与对称性
│   └── regression/               # 黄金基线回归
└── results/                      # 实验产物（图表 / 指标）
```

---

## 核心约定速查

| 项目 | 约定 |
|---|---|
| 世界系 | **ENU**（x 东，y 北，z 天），右手系，重力 `[0,0,-g]` |
| 机体系 | **FLU**（x 前，y 左，z 上），右手系，推力沿 `+z_b` |
| 四元数 | Hamilton 约定，标量优先 `[w,x,y,z]`，`q_wb` 表示 body → world |
| 旋转矩阵 | `R_wb` = body → world，`v_w = R_wb·v_b`，禁止隐式转置 |
| 姿态运动学 | `q̇_wb = ½·q_wb ⊗ [0, ω_b]`，`ω_b` 在机体系 |
| 欧拉角 | ZYX 内旋，**仅作派生输出**，不进入核心状态 |
| 单位 | 全平台 SI，角度一律弧度，单位写入键名后缀 |
| 参数 | 唯一来源 `configs/quad_params.yaml`，禁止硬编码，`null` 即报错 |
| 浮点 | `float64` |
| 随机性 | 种子必须显式传入，禁止全局随机状态 |

详见 `docs/coordinate_system.md`。

---

## 文档索引

| 文档 | 内容 |
|---|---|
| [`docs/architecture.md`](docs/architecture.md) | 分层架构、模块职责、依赖规则、数据流、ADR、**开放问题清单** |
| [`docs/coordinate_system.md`](docs/coordinate_system.md) | 坐标系与姿态约定（冻结），符号表与变换速查 |
| [`docs/parameter_management.md`](docs/parameter_management.md) | 单一数据源、禁止硬编码清单、参数校验规则、变更流程 |
| [`docs/validation_plan.md`](docs/validation_plan.md) | 数学验证、物理对称性、单元测试、闭环实验与阶段门禁 |

---

## 待负责人确认事项

Phase 0 在执行中发现的结构性空缺已记录为开放问题（详见
`docs/architecture.md` §10），其中影响最大的两项：

* **O-5**：长期目标包含"高度控制"，但目录结构中 `controllers/` 下没有对应目录
  （仅有 `attitude` / `rate` / `position`）——需裁决是新增 `controllers/altitude/`
  还是并入 `position/`。**本助手未自行增删目录。**
* **O-1 / O-2 / O-9**：参数装载器落盘位置、数值方法配置文件归属、开源许可证
  （许可证属法律决策，未自行创建 `LICENSE` 文件）。

---

## 许可

尚未确定（见开放问题 O-9）。
