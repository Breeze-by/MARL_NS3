# 三车联合验收 · refresh

[预定工单](refresh.csv) · [完整字段](refresh-results.csv) · [上一轮对照](../deploy05/deployments.csv)

| 组别 | 工程及 T98 | 自主结束 | 结束证据和覆盖达标 | 控制守时 | 实停 ≤10 cm | 严格通过 |
|---|---:|---:|---:|---:|---:|---:|
| 常规 | 9/9 | 6/9 | 6/9 | 4/9 | 43/44 | 3/9 |
| 轻扰动 | 3/3 | 3/3 | 3/3 | 2/3 | 13/15 | 1/3 |
| 组合扰动 | 3/3 | 3/3 | 3/3 | 1/3 | 15/15 | 0/3 |
| 本批合计 | 15/15 | 12/15 | 12/15 | 7/15 | 71/74 | 4/15 |
| 原 field | 11/15 | 3/15 | 3/15 | 6/15 | 53/55 | 1/15 |

超时、受阻、启动失败均留在分母。成功停点包括回撤，取消、中止和旋转单列于原始记录。额外的时钟和快照检查只在本批启用。

| 组别 | 工单 | 结束原因 | 用时 s | T98 s | 停点 | 同步步 | RTF | 严格验收未过项 |
|---|---|---|---:|---:|---:|---:|---:|---|
| 常规 | [W1](refresh-w1/joint-audit.json) | frontiers_exhausted | 70.31 | 20.45 | 4/4 | 7031 | 0.87 | 通过 |
| 常规 | [W2](refresh-w2/joint-audit.json) | frontiers_exhausted | 59.97 | 20.01 | 4/4 | 5997 | 0.89 | control_timely |
| 常规 | [W3](refresh-w3/joint-audit.json) | frontiers_exhausted | 64.97 | 21.09 | 4/4 | 6497 | 0.91 | control_timely |
| 常规 | [X1](refresh-x1/joint-audit.json) | budget | 120.00 | 64.03 | 5/5 | 12000 | 0.91 | finish_supported six_decisions |
| 常规 | [X2](refresh-x2/joint-audit.json) | frontiers_exhausted | 60.24 | 32.80 | 4/4 | 6024 | 0.90 | 通过 |
| 常规 | [X3](refresh-x3/joint-audit.json) | frontiers_exhausted | 61.03 | 36.30 | 5/5 | 6103 | 0.92 | 通过 |
| 常规 | [Z1](refresh-z1/joint-audit.json) | budget | 120.01 | 43.54 | 7/7 | 12001 | 0.96 | finish_supported six_decisions control_timely |
| 常规 | [Z2](refresh-z2/joint-audit.json) | frontiers_exhausted | 61.33 | 25.76 | 4/4 | 6133 | 0.97 | control_timely |
| 常规 | [Z3](refresh-z3/joint-audit.json) | budget | 120.00 | 27.19 | 6/7 | 12000 | 0.91 | finish_supported six_decisions control_timely arrival |
| 轻扰动 | [W2](refresh-mild-w2/joint-audit.json) | frontiers_exhausted | 66.22 | 21.68 | 3/5 | 6622 | 0.89 | arrival |
| 轻扰动 | [X2](refresh-mild-x2/joint-audit.json) | frontiers_exhausted | 64.91 | 32.29 | 4/4 | 6491 | 0.91 | control_timely |
| 轻扰动 | [Z2](refresh-mild-z2/joint-audit.json) | frontiers_exhausted | 66.03 | 26.19 | 6/6 | 6603 | 0.95 | 通过 |
| 组合扰动 | [W3](refresh-combo-w3/joint-audit.json) | frontiers_exhausted | 65.46 | 20.99 | 5/5 | 6546 | 0.88 | control_timely panel |
| 组合扰动 | [X3](refresh-combo-x3/joint-audit.json) | frontiers_exhausted | 61.33 | 36.00 | 4/4 | 6133 | 0.90 | control_timely panel |
| 组合扰动 | [Z3](refresh-combo-z3/joint-audit.json) | frontiers_exhausted | 110.61 | 84.99 | 6/6 | 11061 | 0.96 | panel |
