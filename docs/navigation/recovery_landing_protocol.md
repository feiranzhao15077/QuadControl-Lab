# 备用定位条件下的认证降落协议

_2026-10-27；首次物理试验前冻结。静态 L2 森林，参考速度 0.18 m/s。_

---

## 📋 范围与前置条件

主位置测量超时后，仅当独立噪声的模拟备用位置仍有效，才允许按既有协议切换、沿已认证走廊减速。随后使用有限量程、24 视向的模拟深度和备用估计位置认证当前下降空间；通过认证才进行受控下降、模拟接地和电机衰减。整个原任务仍为 FAILED。PX4 将可用局部位置作为多旋翼 Land 模式的前置条件；本项目没有移植其降落模式。[^px4]

两个滤波器共享 IMU 和理想航向；备用位置源不是 GPS 或光流。地面是已知平面，深度传感器使用原有的支撑平面过滤假设，保留所有障碍测量。既有估计器时效、Q/R/P0、创新门限和控制器不变。真值仅用于传感器生成及独立物理审计。

```mermaid
flowchart LR
    accTitle: Certified simulated emergency landing
    accDescr: After a valid backup-position switch the vehicle brakes, settles and acquires a complete fresh depth scan; landing requires a certified vertical swept volume and valid observations throughout.
    failover["备用定位切换"] --> stop["既有走廊内减速"]
    stop --> scan["稳定后收齐 24 个新视向"]
    scan --> certificate{"完整下降体积已认证"}
    certificate -->|是| land["受控下降、接地和电机衰减"]
    certificate -->|否| reject["拒绝新控制和物理区间"]
    land --> failed["任务保持 FAILED"]
```

## 🧪 试验与门槛

正常减速沿用已冻结的 2 s 停止轨迹、0.5 m 位移和 5 s 停稳限值。估计速度须不高于 0.02 m/s，跟踪误差不高于 0.03 m 并稳定至少 0.5 s；随后收齐稳定开始之后的 24 个不同视向，最旧视向距认证时刻不超过 1.25 s。自故障起 12 s 内不能完成稳定与扫描则拒绝。

下降轨迹须通过观测地图对完整扫掠体积的认证，并保持原有 0.25 m 连续障碍净空、0.25 m/s 最大速度、0.10 m 最大跟踪误差、0.50 m/s² 最大空中加速度和 0.05 m 位置估计误差。模拟落地还须满足原 0.15 m/s 接触速度、0.01 m 穿透上限、至少两个实际接触支脚，以及末旋翼速度小于 1 rad/s。地面接触是明确的障碍净空例外。

| 固定试验 | 主/备场景 | 预期 |
| --- | --- | --- |
| `landing_seed1`、`landing_seed2`、`landing_seed3` | 主位置 60 s 后丢失，三组既有种子 | 认证下降、实际模拟接地与停机；任务 FAILED |
| `landing_seed1_repeat` | 与第一组完全相同 | 物理状态摘要逐位一致 |
| `blocked_landing` | 预先在预计停止点正下方添加固定地面箱体 | 垂直体积认证拒绝，不进入 LAND |
| `depth_lost_before_landing` | 64 s 起停止深度观测 | 深度过期后拒绝，不进入 LAND |
| `backup_lost_during_landing` | 70 s 起停止备用位置 | 在 LAND 中失效后拒绝，不计作接地 |

所有条件、种子、障碍与门槛见[机读协议](../../configs/autonomy/recovery_landing_v1.json)。主位置源按上轮协议在 70 s 后恢复投递，但失效的主估计器不自动恢复或切回。障碍箱只添加到单独的拒绝场景，并进入模拟传感器和独立审计世界；规划和认证不读取完整真值地图。

## 🔍 独立验证与结论边界

独立审计重放备用位置噪声及滤波器，按深度包和当时估计姿态重建观测地图，复核稳定后的 24 视向和下降认证。独立物理审计以位置到障碍盒距离的保守界检查每个 1 ms 区间，并检查实际接触、速度及末旋翼。除添加障碍的案例外，故障前 60,000 个区间与各自历史停止试验逐位比较。

深度过期、下降通道不可认证或备用估计失效时拒绝后的记录不代表飞机已安全停止或降落。该协议不证明持续失效情况下的实机安全，也不覆盖风、偏置、真实视觉、动态障碍、未知地形或共享 IMU/航向故障。

[^px4]: [PX4 多旋翼 Land 模式官方文档](https://docs.px4.io/v1.17/en/flight_modes_mc/land)，2026-10-27 查阅。
