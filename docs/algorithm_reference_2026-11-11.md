# 控制算法参考与适配判断

查阅日期：2026-11-11。针对用户“是否有适合参考的算法”的定向检索，不是完整文献综述。本次仅查阅、筛选和记录，没有安装求解器、替换飞控或运行新仿真。现有物理模型与失败记录保留。

推荐顺序是先做离线最优控制可行性检验，再决定是否实现在线NMPC；执行器动态/功率微分分配作为分配层的另一参考，不是必须与直接电机控制NMPC叠加的模块。下列项目均不是本五旋翼构型的现成实现。

| 方法 | 对本项目的用途（研究判断） | 已核对来源与限制 |
|---|---|---|
| 直接多重射击的离线最优控制；CasADi建模、IPOPT求解 | 联合安排完整动作中各电机驱动，允许尾桨提前启动；先检验当前控制策略是否漏掉可行方案 | CasADi官方文档提供多重射击/配点Python示例。UZH的rpg_time_optimal提供普通四旋翼时间最优规划Python示例；应借鉴问题组织，加入本项目电机动态、功率和尾桨模型，不能直接使用其原机替代本机 |
| 含执行器状态与未来参考的非线性模型预测控制（NMPC） | 找到离线收益后，逐控制周期重规划，验证该收益能否在反馈控制下保持 | acados官方提供Python MPC、RTI及约束相关示例；UZH data_driven_mpc可参考名义MPC组织。后者README主要支持旧Ubuntu/ROS环境，本Windows研究环境尚未安装或验证兼容性 |
| 归一化/功率微分分配（NDA/PDA） | 研究速度相关加减速限制、执行器动态以及效率与响应速度的取舍；未来转向执行器也可参考 | Cuniato等arXiv:2412.16107v4的VII/VIII节。原平台有多个可倾旋翼，本单尾桨不具备相同自由度，不能照搬满秩/冗余假设；本次未确认对应作者官方代码仓库，不称可直接运行 |

## 第一项为什么优先

当前配置的预测时域10ms、尾桨响应时间常数90ms，后者是研究假设。分配器评价恒定当前合力/力矩请求，尚不评价完整未来参考与机体状态演化。增加预测步数但仍冻结当前请求，不等同于任务级NMPC。

离线方法能先研究“有无经过验证的更好控制序列”，避免把在线求解速度与构型能力混在一起。CasADi是建模/自动求导工具，IPOPT是非线性规划求解器；两者名称本身不代表已经解决本项目控制问题。需要按同一动力学建立可微预测模型，并与既有Python仿真核对。

建议最小检验为保持现有0.87s俯仰反转参考、精度及恢复条件，A/B/C均优化完整电机驱动序列，保留各自质量/重心/惯量与共同模型功率预算。若允许预转，必须计入同一准备阶段的时间、能量和状态影响。多初值结果再由既有Python动力学独立重放并检查约束，不能只展示优化器节点。

该步骤通过后才考虑改变动作时序或搜索更短时长，且三组都获得相同优化机会。非凸局部求解未找到解不能证明物理不可行；离线可行也不等于实时闭环可实现或实物验证。

## 来源

1. Foehn, Romero, Scaramuzza. *Time-Optimal Planning for Quadrotor Waypoint Flight*. Science Robotics, 2021, 6(56), eabh1221. DOI: 10.1126/scirobotics.abh1221。已核对[arXiv记录](https://arxiv.org/abs/2108.04537)及[作者示例仓库](https://github.com/uzh-rpg/rpg_time_optimal)的README、Python/CasADi使用说明。此处只借鉴全程动态约束与时间优化思路；本固定姿态动作不需要先引入论文的航点进度互补约束。
2. [CasADi官方最优控制说明](https://web.casadi.org/docs/#optimal-control-with-casadi)：直接多重射击、配点、Python示例；模型需用其符号表达重新实现，不是对任意现有Python函数自动求导。
3. [acados官方功能与示例](https://docs.acados.org/features/)：Python闭环MPC、RTI、非线性代价/约束、非均匀时间网格。这里只核对功能，不预告本机实时性能。
4. [UZH data_driven_mpc作者仓库](https://github.com/uzh-rpg/data_driven_mpc)：名义模型与数据驱动扩展、轻量Python仿真、acados依赖。建议先参考名义MPC部分；当前研究没有实测数据，不把学习模型补偿作为必要步骤。读取README，没有运行其代码。
5. Cuniato等. *Allocation for Omnidirectional Aerial Robots: Incorporating Power Dynamics*. [arXiv:2412.16107v4](https://arxiv.org/html/2412.16107v4)，2026-04-10更新；初版2024-12-20。核对摘要、章节结构及功率微分分配相关段落。本项目此前引用v1，旧记录不改写；本次明确记录新版。不能将其多倾转旋翼的实验提升比例移植为本机预期收益。

## 检索与访问记录

使用paper-lookup技能的arXiv Atom解析器；Windows下以curl.exe发送一次公开API请求，无凭据。端点 `https://export.arxiv.org/api/query`，参数 `search_query=ti:"Time-Optimal Planning for Quadrotor Waypoint Flight" OR ti:"Allocation for Omnidirectional Aerial Robots"`、`max_results=5`。HTTP 200，total_results=3，返回3条；保留精确题名匹配的2108.04537、2412.16107，排除与本次重点不符的视觉感知扩展2603.04305。

原始XML与解析JSON保存在 `sources/algorithm_reference_20261111`。另通过网页检索发现官方项目，并直接读取作者仓库/官方文档，未用论坛或二手文章作为技术依据。

访问局限：作者时间最优论文PDF首次得到可检索文本，后续定位请求超时；GitHub src目录网页访问失败，因此不声称逐文件审查该仓库实现。上述算法建议基于已读官方文档、仓库说明和论文记录；代码接入仍需下一阶段核验。

当前筛选可以在现有模型下完成。具体定义多阶段优化、四元数约束、执行器功率约束与收敛验收属于关键设计决策，真正开始实现前按用户约定提醒切换Astra。
