# Phase 7 V2 独立验收

最终状态：**PASS_G7_V2**。

本轮使用独立于开发回归的新 80 个几何场景，控制器、动力学、估计器、传感器生成和认证算法在运行期间冻结。原 V1 失败及开发回归记录保留，未替换任何任务。

| 组别 | 完成/声明 | 通过 | 失败 |
|---|---:|---:|---:|
| known_truth | 20/20 | 20 | 0 |
| known_estimated | 20/20 | 20 | 0 |
| observed_truth | 20/20 | 20 | 0 |
| observed_estimated | 20/20 | 20 | 0 |

四次额外复现不计入主任务成功率，结果见 report.json。所有主任务、失败原因和未通过的展示尝试均可追溯到原始 manifest。

四组采用相同几何家族分布，但组间任务不是配对地图，因此组间曲线不代表估计器的因果性能比较。

![全部 80 个主任务的结果、跟踪误差、净空与物理时长](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/phase7/figures-4ef7200a609d4cd08b40e1c647a9470d/phase7-outcomes.png)

通过任务最小障碍物净空：0.856399972930825 m；最大跟踪误差：0.05117106114553085 m；最长单次规划/认证：0.07931170001393184 s。已独立重建 16,048,440 个主任务的 1 ms 物理区间。安全门槛仍为 0.25 m、0.10 m 和 2 s。

本结论限于固定五类静态几何分布、理想辅助定位和理想深度。V2 明确新增扫描头像素网格滚转动作假设，使用 0°/22.5°/45°/67.5° 扫描。4 m 量程、12×8 分辨率、120° FOV、20 Hz 采样及位姿误差预算保持原值；不宣称真实噪声、动态障碍或真实硬件表现。

- [p7v2_known_estimated_01 实际 Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-fdbe6042d77149a783add0edc92c6263/video-export-e9c33b8fcb464b8a8d1f22965fcfac81/demonstration.mp4)
- [p7v2_observed_estimated_01 实际 Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c5078054b02348b7af653808a63dc26c/video-export-7cbbdfec223d45bf84b17d3bde908023/demonstration.mp4)

[完整指标、源码指纹及证据路径](C:/Users/15077/.codex/artifacts/quadcontrol-phase7-v2/delivery-bf770c9673be491d9e81b2a8b9a16d72/report.json)。

[原始批次](C:/Users/15077/.codex/artifacts/quadcontrol-phase7-v2/campaign-v2-aa64a84168834ee287bc6c2a6a894760/manifest.json)。
