# 逐测量航向来源绑定交付

日期：2026-10-30。结果：**HEADING_EPOCH_BINDING_PASS_WITH_AUDIT_REPAIR**。

新增显式启用的 V2 先验融合模式。航向测量携带 `sensor_epoch`，噪声和偏差处理保留此字段；
估计器把每个航向包的 epoch 与独立校准证书绑定。标识缺失或不匹配时，在传播、位置融合或航向融合前拒绝，
锁定 INVALID，不更新时间戳。恢复原标签不能恢复已失效估计器；非活跃先验也不能自动降级为 V1。

来源标签由独立配置的模拟测量源发出，不从证书复制给接收包。V1 继续用于历史研究复现；森林任务没有默认启用 V2。
物理模型、控制器、Q/R、NIS 门限、时效和数值融合算法保持原设置。

## 四次闭环试验

每例一次，共四次，无物理重试或结果后门限调整。

| 用例 | 终态 | 主要证据 |
| --- | --- | --- |
| legacy_nominal | COMPLETED / READY | 26.6 秒，历史完整物理状态摘要复现 |
| bound_nominal | COMPLETED / READY | 26.6 秒，姿态 RMS 0.026926° |
| epoch_replaced | FAILED / INVALID | 10 秒只更换来源标签即拒绝，航向数值未变 |
| epoch_missing | FAILED / INVALID | 10 秒只移除来源标签即拒绝，航向数值未变 |

两项正常试验的全部物理 CSV、控制 JSONL、原始航向 JSONL 完全相同。
V2 的 5320 条估计记录仅删除新增 epoch 字段的字节后，与 V1 全部估计记录逐字节相同。
历史完整物理状态摘要为 `e5a358b121b2e727b9304d0bbd054aad827161e63132abe82d30a3f2aab14510`。

拒绝试验的物理、控制、原始航向记录是 V1 正常对照的完整前缀；其估计记录是 V2 正常对照的完整前缀。
最后接受航向为 9.95 秒，最后控制为 9.99 秒。10 秒物理状态已经提交，此后没有新的物理状态，
也没有接受 10 秒估计或输出该时刻控制。原始来源日志和拒绝事件保留不匹配或缺失的标签。
原物理、接受前缀估计及完整协方差检查通过；拒绝任务仍 FAILED，未降落、未停转电机。
这里的数值拒绝没有安全悬停或降落的含义。

## 审计修复与测试

最初总体验收为 FAIL：原比较代码在删除 metadata 后重新输出 JSON，并把 Windows CRLF 改为 LF，
导致本来相同的其他字段未通过字节比较。原始失败清单保留为 `manifest-original-failed.json`。

修复只改变离线比较：从原始字节中删除一次新增字段，不重写其余 JSON 或换行。
独立复核工具要求冻结源码的差异严格等于这段审计替换及所需导入，并检查全部原始物理文件摘要不变。
原始冻结归档保留；完整 `source_unchanged` 如实为 false，另记录原试验及原审计完成前源码均未改变。
不重跑物理、不改变任何验收门限，因此最终结果明确标记为 PASS_WITH_AUDIT_REPAIR。

相关测试共 **75 项通过**：先完成 72 项测量合同、估计器、旧航向路径及来源绑定测试，
再补充 3 项离线字节比较测试，覆盖 CRLF、LF 和缺失字段拒绝。
测试证实错误 epoch 在任何数值更新前被拒绝，状态、协方差和接受时间均不改变。

## 能力边界与后续

epoch 是传输层声称的来源及校准批次，不是硬件认证、密码签名或防伪机制。
来源变化在下一次航向包到达时检查；没有航向包时沿用原时效拒绝。
伪报旧 epoch 或同一 epoch 下缓慢漂移仍可能漏检。未增加热切换、备份组合、真实传感器驱动或安全降落策略。

下一步先研究同一来源下缓慢漂移的可检测性及校准重新获取条件，再决定如何接入森林任务的故障响应。

## 证据

便携清单：`results/autonomy/heading_source_epoch_summary.json`。
原始数据：`C:\Users\15077\.codex\artifacts\quadcontrol-heading-source-epoch\epoch-f26c1fb69668422a8ef2fca05e5b97bd`。

```powershell
# 仅复核已有证据，不执行物理试验
.venv\Scripts\python.exe -m tools.audit_heading_source_epoch --manifest C:\Users\15077\.codex\artifacts\quadcontrol-heading-source-epoch\epoch-f26c1fb69668422a8ef2fca05e5b97bd\manifest.json
```
