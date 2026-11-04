# M4 制动视距与深度生成优化

## 效果对照

| 对照项 | YOPO 官方随机森林 | QuadControl 已有证据 |
| --- | --- | --- |
| 林地 | `YOPO-Simple` 的 `maze_type=5`，官方配置使用种子 3 和树点云 | 固定 L2 混合树群，Unity 显示已验证的 17 树场景 |
| 观察方式 | 官方示例在 RViz 展示传感器、轨迹与目标交互 | 实际 Unity 跟随视角，青线显示 Python 已选参考，绿线显示已飞历史 |
| 当前比较范围 | 公开示例画面与配置 | 固定路线闭环和 0.15 m/s 参考上限。两套系统的场景、传感器和时钟分别记录 |

[YOPO 官方随机森林图](https://github.com/TJU-Aerial-Robotics/YOPO/blob/bd8a7f91953cfef9f1aa9a48d7ff0ab7bceee132/docs/random_forest.png) · [官方示例与启动说明](https://github.com/TJU-Aerial-Robotics/YOPO/blob/bd8a7f91953cfef9f1aa9a48d7ff0ab7bceee132/README.md#test-the-policy) · [随机森林配置](https://github.com/TJU-Aerial-Robotics/YOPO/blob/bd8a7f91953cfef9f1aa9a48d7ff0ab7bceee132/Simulator/src/config/config.yaml) · [QuadControl Unity 证据索引](../../results/autonomy/curve_viewer_summary.json)

YOPO 的官方示例作为外部画面参照，本轮在本机执行的是 QuadControl。实时因子、速度与通过率只由本项目试验计算。

## 前向准入与旧曲线保留

SUPER 的备份规划在已知自由空间中构建走廊，并在启用相应配置时按视场和感知距离裁剪。QuadControl 借鉴这项约束，在活动曲线重接前用独立前向包检查制动距离之外的探测小球。[SUPER 论文](https://doi.org/10.1126/scirobotics.ado6187) · [SUPER 官方规划实现](https://github.com/hku-mars/SUPER/blob/2ad3419c127a617c6d7df6925e81a14175a9c096/super_planner/src/super_core/super_planner.cpp)

所需前向距离由三项组成。

- 旧曲线的参考速度上界乘以响应预算。响应预算包括捕获包龄、10 ms 控制周期和 100 ms 活动曲线计算预算。
- 已认证的标准制动族速度上界乘以制动时间。该项给出参考制动行程的上界。
- 0.16 m 前向余量。探测小球另外包含原定位、姿态和小球半径余量。

前向包须在 75 ms 时效内，并证明沿当前参考速度方向、距离达到上述预算的小球位于测得自由空间内。该检查只为重接增加一道准入条件。原六向观测地图仍证明候选轨迹及其完整制动族，旧曲线与旧制动证书在新候选成功前保持有效。活动重接计算上限为 100 ms，起降和原有规划继续沿用各自门槛。该同步仿真在计算期间保持控制边界，响应预算用于当前开发档的保守前向筛选。

## 深度生成广相

扫描与前向相机在原深度生成之前，用点到盒的最小距离与相机前半空间排除无贡献的障碍盒。保留的盒子维持原顺序，原射线与裁剪、遮挡、噪声及像素自由半径运算继续执行。只在模拟传感器内部使用其已有的几何输入，导航器仍仅接收测量和估计位姿。

## 验收结果

113 个记录姿态的四轮交替组件测量中，深度包和首命中标识在两种执行路径上完全一致。深度生成中位耗时从 15.09 ms/包降至 8.04 ms/包，组件加速 1.88 倍。正常视距架次与上轮正常前向试验的十份数值文件逐字节一致，涵盖 176,391 条物理样本，以及控制、估计、两路深度和连续净空记录。

| 架次 | 前向结果 | 物理结果 | 主循环墙钟 / 实时因子 |
| --- | --- | --- | ---: |
| 正常前向视距 | 所需探测距离 0.473–0.482 m；16 次重接，最长连续 15 次；2 次未覆盖保留旧曲线 | 176.391 仿真秒完整起降 | 377.219 s / 0.468 |
| 新鲜短视距 | 将前向包的可证自由半径限制到 0.18 m；4 次因视距不足拒绝，0 次重接 | 187.171 仿真秒完整起降，187,171 条物理样本与冻结的原曲线基线逐字节一致 | 294.781 s / 0.635 |

16 次成功活动重接的计算耗时 P95 为 40.1 ms，最大 41.1 ms，均在 100 ms 预算内。两架次共独立复核 23 条已提交曲线及其完整制动族，起飞、降落、物理及估计门槛通过。42 项相关测试通过。整段墙钟来自两种视距策略各一次串行运行，组件对照用于判断深度生成的增益。当前参考速度上限为 0.15 m/s，整段实时因子 1.0 仍待达到。

## 复现

[预声明协议](../../configs/autonomy/curve_braking_sight_v1.json)固定运行角色、历史基线和官方参考版本。[结果索引](../../results/autonomy/curve_braking_sight_summary.json)保存原始日志与源码快照的位置和哈希。

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.venv\Scripts\python.exe -m tools.accept_braking_sight --output-root <证据目录>
```
