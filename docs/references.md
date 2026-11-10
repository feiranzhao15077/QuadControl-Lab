# 来源与有限相关研究

_查阅日期：2026-11-10；本阶段为可行性研究，不是系统综述或专利新颖性检索_

## 📁 项目来源

实际开发仓库：`E:\deepseekworks\QuadControl-Lab-v2-autonomy`，读取时分支 `feat/autonomy-unity-viewer`，提交 `77bd8a32babe648561d2d92be6fe3990ae521d0d`。原始构想在 `docs/project/tail_auxiliary_rotor_concept.md`。四份原文快照及 SHA-256 存于本目录的 `sources/manifest.json`；现有四旋翼参数是设计/推导得到的仿真基准，不是实机辨识。

## 📚 外部参考及适用范围

| 来源 | 本阶段参考什么 | 不据此声称什么 |
|---|---|---|
| Porter, Shirinzadeh & Choi, 2016, *Modelling and Daisy Chaining Control Allocation of a Multirotor Helicopter with a Single Tilting Rotor*，Electronics 5(4),81，DOI 10.3390/electronics5040081 [^1] | 单个可倾旋翼、力与姿态解耦、受约束执行器可行域；作者机构全文描述建模与实验 | 该文实验是四旋翼中一个旋翼可倾，不等于本构想的额外第五尾桨；其近悬停假设不证明本构想倒飞 |
| Faessler, Falanga & Scaramuzza, 2017, *Thrust Mixing, Saturation, and Body-Rate Control for Accurate Aggressive Quadrotor Flight* [^2] | 高机动时电机动态、推力分配和饱和必须共同考虑 | 普通四旋翼控制结果不能直接迁移为第五尾桨的能力证明 |
| Gupta, Kothari & Abhishek, 2017, *Modeling and Control of Inverted Flight of a Variable-Pitch Quadrotor*, arXiv:1709.06407 [^3] | 负推力与倒置控制是相关的物理比较方向；本轮只读取摘要 | 不把变距四旋翼替换成本构想，不把摘要中的仿真翻转认作本构想实物验证 |
| PX4 开源项目官方 Actuator Configuration and Testing 文档 [^4] | 电机位置、方向、转向伺服范围及控制用途的明确参数化 | 未移植其整套机型或声称其现有机型直接支持本布局 |

原出版商页面访问曾遇到 HTTP 429，随后取得作者机构 Monash 托管的同一篇全文。论文只用于查阅相关机制和建模边界；本研究数值均来自本地代码和明确假设，未从论文移植整机参数。

已存在“单个可倾旋翼”的相关研究，所以不能把这个宽泛概念本身当作已经确认的新颖点。尾部额外旋翼与伸缩折叠组合的具体贡献，只有在明确功能收益、详细检索及实证后才能进一步判断。

[^1]: [作者机构托管全文](https://researchmgt.monash.edu/ws/portalfiles/portal/202975072/180437864_oa.pdf)，出版页：[Electronics](https://www.mdpi.com/2079-9292/5/4/81)。查阅摘要、动力学与实验描述，未宣称逐式复现。
[^2]: [作者实验室全文](https://rpg.ifi.uzh.ch/docs/RAL17_Faessler.pdf)。查阅摘要、引言及建模/饱和动机。
[^3]: [arXiv 原始记录与摘要](https://arxiv.org/abs/1709.06407)。仅摘要级查阅。
[^4]: [PX4 官方执行器与转向伺服文档](https://docs.px4.io/main/en/config/actuators)。查阅电机几何与转向伺服配置部分；在线 main 文档会继续变化。
