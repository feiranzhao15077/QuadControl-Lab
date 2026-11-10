# 第一阶段文献补查：先核实能力与先例，再确定方案

_2026-11-10 · 定向检索与来源核对；不是系统综述或新颖性检索_

后续状态：本记录保留当时阅读范围；同日后续已取得Imamura原文，新增参数与来源问题见 [参数复核报告](parameter_review_report.md)。

## 📋 Material Passport

问题：尾部额外单个可转向旋翼，对于大角度和短时倒飞，有哪些接近的先例、必须考虑的物理与可借鉴的开源实现？用户原构想及优先目标保持不变。

前一轮做了有限来源核对，但尚不足以支持下一阶段结构选择。已经完成的第一阶段成果是**条件明确的最小模型分析**，不是“文献与硬件已充分论证的可行方案”。本次补充资料依据，不修改已保存的实验记录，也不重跑仿真。

## 📚 优先资料与已核实范围

| 资料 | 为什么相关、如何实现、报告了什么 | 与本构想的区别及阅读范围 |
|---|---|---|
| Imamura, Miwa & Hino (2016), *Flight Characteristics of Quad Rotor Helicopter with Thrust Vectoring Equipment*, JRM 28(3),334–342；DOI 10.20965/jrm.2016.p0334 [^1] | 对比额外推进器、矢量喷口、可倾主旋翼等推力矢量方式，目标是保持位置和机身水平、抵抗扰动。原文 §4.1 的可检索片段描述左右两侧的额外涵道风扇和双轴转向机构。 | 比泛泛的倾转旋翼研究更接近“保留四主旋翼、增加辅助推力”，但不是单个尾桨。出版页摘要与书目已核实；PDF端点超时，仅取得索引片段，未完整审阅参数和实验表，不引用整机重量/效率数值。 |
| Albers, Trautmann, Howard, Nguyen, Frietsch & Sauter (2010), *Semi-autonomous flying robot for physical interaction with environment*, IEEE RAM，441–446；DOI 10.1109/RAMECH.2010.5513152 [^2] | 检索到“增加推进器以产生壁面接触力”的接近先例，值得优先追读。 | KIT机构记录核实作者、年份、页码和DOI；本轮未取得原文。第五桨详细布局和性能仍列为待原文核实，不据二手描述写成已证实设计。 |
| Porter, Shirinzadeh & Choi (2016), *Modelling and Daisy Chaining Control Allocation of a Multirotor Helicopter with a Single Tilting Rotor*，Electronics 5(4),81 [^3] | 单个可倾旋翼用于横向加速与姿态解耦，并研究受约束分配；作者机构全文有建模及实验。 | 前轮已读相关部分。实验是四旋翼中一个主旋翼可倾，不是额外第五尾桨；近悬停验证不能外推倒飞。 |
| Cutler & How (2015), *Analysis and Control of a Variable-Pitch Quadrotor for Agile Flight*, J. Dynamic Systems, Measurement, and Control 137(10),101002；DOI 10.1115/1.4030676 [^4] | 变距使反向推力与快速推力变化成为可能；机构摘要明确报告执行器实验与特技飞行试验。MIT项目页说明其变距执行器正负桨距切换约0.07 s。 | 核实机构书目、摘要及作者项目说明，未逐式复现。0.07 s 属于该变距装置，不能用作我们的尾桨转向时间。该研究用于比较倒飞所需能力，不作为替代用户构想的方案。 |
| Falanga, Kleber, Mintchev, Floreano & Scaramuzza, *The Foldable Drone: A Morphing Quadrotor that can Squeeze and Fly*，2018年接受的作者预印本 [^5] | 四机臂可独立折叠；正文 §III 明确同步更新质心、惯量和推力到力矩的映射，报告真实变形飞行实验。 | 已读取作者PDF的摘要、结构和控制相关部分。其主桨机臂折叠与我们的单尾机构不同，不能沿用其参数；可借鉴按构型更新物理模型的方法。 |
| Faessler, Falanga & Scaramuzza (2017), *Thrust Mixing, Saturation, and Body-Rate Control for Accurate Aggressive Quadrotor Flight* [^6] | 考虑电机动态及饱和，改善高机动控制；相关真实四旋翼实验与开源框架可作为对照。 | 前轮已有核对。它提醒我们先建立足够强的原四旋翼对照，不能把较弱开环基线的不足算成尾桨收益。 |

这里的“作者报告实验”不等于我们已独立复现实验。没有原文参数支持的尺寸、机构质量、桨系数和带宽，仍保持研究假设标签。

## ⚙️ 开源参考的用途

- [RPG Quadrotor Control](https://github.com/uzh-rpg/rpg_quadrotor_control)：作者维护的控制研究框架，README关联高机动饱和与旋翼阻力论文，可借鉴基准控制与验证方法；本轮只查看公开项目说明，未审计代码或安装。
- [Agilicious](https://github.com/uzh-rpg/agilicious)：面向自主高机动的软硬件研究框架，可用于确认原四旋翼对照应具备的能力；未移植其整机设计。
- [PX4 执行器文档](https://docs.px4.io/main/en/config/actuators)：位置、推力方向、转向范围和力矩效能的显式参数化参考；已有转向伺服支持并不等于已支持本构想的全部机构和动作。

上述项目不改变“Python负责物理和时间”的要求。后续如复用代码，先选出具体模块并建立独立工作树；当前未进行代码移植。

## 🔎 本次检索记录与限制

使用网页检索发现资料，优先访问出版商、作者机构仓储、作者实验室和官方开源仓库。主要检索式包括：

```text
quadrotor additional fifth rotor thrust vectoring tail rotor acrobatic pentarotor
quadcopter auxiliary tail rotor inverted flight fifth propeller tilting
pentarotor tilting fifth rotor omnidirectional aerial vehicle
Albers 2010 quadrotor fifth propeller wall contact autonomous flying robot physical interaction
"Flight Characteristics of Quad Rotor Helicopter" pdf 2016
"Flight Characteristics of a Quadrotor Helicopter Using Extra Deflecting Thrusters" pdf
"The Foldable Drone" mass inertia folding
Cutler How Analysis and Control of a Variable-Pitch Quadrotor for Agile Flight
site:github.com UZH RPG rpg_quadrotor_control aggressive flight
```

随后按标题、DOI追踪原始记录。无年份硬过滤；旧研究用于确定先例，未因年代排除。普通直升机尾桨、纯固定翼倾转机、论坛视频和产品宣传未作为设计结论证据。检索发现的综述仅用来追溯 Albers 等原始论文。没有逐库全量计数、完整引文追踪或专利检索，不能声称检索穷尽，也不能由“未检出完全相同方案”推断创新性。

访问限制：Imamura 论文在 J-STAGE 和出版商的PDF端点多次未能完整读取；Albers 原文未取得。已有可公开访问的元数据、摘要与部分索引内容不等同于全文阅读。这两项是进一步参数提取前的明确缺口。

## 🎯 对当前研究的影响

1. 额外推力和单旋翼转向均已有相关先例；真正需要证明的是**用户这个尾部位置与伸缩折叠组合，对指定动作带来的净收益**。
2. 现有接近资料较直接支持姿态与平移解耦、抗扰和接触作业；本轮没有取得“与本构想相同布局已实证改善倒飞”的证据。任务目标仍由用户决定，不因资料方向不同而替换。
3. 约1%的理想翻转收益缺乏硬件依据，尚不能据此确定25 g、0.30 m、4 N方案。先核对执行器完整质量、推力/反扭矩曲线、推力响应和舵机带载响应，再修订范围。
4. 前轮倒置悬停无解是明确几何和推力假设下的解析结论；本次资料未推翻它。它也不等于所有尾部构型或动态倒飞都无效。
5. 下一步应先把最接近文献的结构与参数提取清楚，并建立原四旋翼闭环机动基准，再比较同一供电约束、同一完整动作下的增益。复杂控制分配、模式切换和三维机构暂不据当前假设定型。

[^1]: [出版商原始记录与摘要](https://www.fujipress.jp/jrm/rb/robot002800030334/)；[J-STAGE原始记录](https://www.jstage.jst.go.jp/article/jrobomech/28/3/28_334/_article/-char/en)；[可检索PDF入口](https://www.jstage.jst.go.jp/article/jrobomech/28/3/28_334/_pdf)。
[^2]: [KIT机构书目](https://publikationen.bibliothek.kit.edu/1000037082)。详细布局仍待原文核实。
[^3]: [Monash作者机构全文](https://researchmgt.monash.edu/ws/portalfiles/portal/202975072/180437864_oa.pdf)。
[^4]: [MIT论文记录与摘要](https://dspace.mit.edu/entities/publication/cbf41dbd-220c-4616-b300-c116ec7841be)；[MIT作者实验室项目说明](https://acl.mit.edu/projects/variable-pitch-quadrotor)。
[^5]: [作者实验室PDF](https://rpg.ifi.uzh.ch/docs/RAL18_Falanga.pdf)；[项目及实验入口](https://rpg.ifi.uzh.ch/foldable_drone/index.html)。本次未播放视频，实验描述依据正文。
[^6]: [作者实验室PDF](https://rpg.ifi.uzh.ch/docs/RAL17_Faessler.pdf)。
