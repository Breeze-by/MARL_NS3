# 三车联合验收 · joint

[预定工单](joint.csv) · [完整字段](joint-results.csv) · [上一轮对照](../deploy05/deployments.csv)

| 组别 | 工程及 T98 | 自主结束 | 结束证据和覆盖达标 | 控制守时 | 实停 ≤10 cm | 严格通过 |
|---|---:|---:|---:|---:|---:|---:|
| 常规 | 8/9 | 4/9 | 4/9 | 6/9 | 47/49 | 1/9 |
| 轻扰动 | 3/3 | 2/3 | 2/3 | 3/3 | 15/15 | 2/3 |
| 组合扰动 | 3/3 | 1/3 | 1/3 | 3/3 | 17/18 | 0/3 |
| 本批合计 | 14/15 | 7/15 | 7/15 | 12/15 | 79/82 | 3/15 |
| 原 field | 11/15 | 3/15 | 3/15 | 6/15 | 53/55 | 1/15 |

超时、受阻、启动失败均留在分母。成功停点包括回撤，取消、中止和旋转单列于原始记录。额外的时钟和快照检查只在本批启用。

| 组别 | 工单 | 结束原因 | 用时 s | T98 s | 停点 | 同步步 | RTF | 严格验收未过项 |
|---|---|---|---:|---:|---:|---:|---:|---|
| 常规 | [W1](joint-w1/joint-audit.json) | frontiers_exhausted | 78.40 | 21.68 | 6/7 | 7840 | 0.85 | arrival |
| 常规 | [W2](joint-w2/joint-audit.json) | frontiers_exhausted | 117.46 | 19.50 | 5/6 | 11746 | 0.88 | arrival |
| 常规 | [W3](joint-w3/joint-audit.json) | blocked | 63.09 | 19.80 | 3/3 | 6309 | 0.84 | finish_supported six_decisions |
| 常规 | [X1](joint-x1/joint-audit.json) | scan_failed | 105.04 | — | 5/5 | 10504 | 0.83 | qualified finish_supported six_decisions control_timely |
| 常规 | [X2](joint-x2/joint-audit.json) | frontiers_exhausted | 85.93 | 50.56 | 5/5 | 8593 | 0.87 | control_timely |
| 常规 | [X3](joint-x3/joint-audit.json) | budget | 120.00 | 94.01 | 2/2 | 12000 | 0.84 | finish_supported six_decisions control_timely |
| 常规 | [Z1](joint-z1/joint-audit.json) | budget | 120.00 | 84.17 | 6/6 | 12000 | 0.92 | finish_supported six_decisions |
| 常规 | [Z2](joint-z2/joint-audit.json) | frontiers_exhausted | 102.83 | 72.84 | 6/6 | 10283 | 0.93 | 通过 |
| 常规 | [Z3](joint-z3/joint-audit.json) | budget | 120.00 | 28.29 | 9/9 | 12000 | 0.92 | finish_supported six_decisions |
| 轻扰动 | [W2](joint-mild-w2/joint-audit.json) | frontiers_exhausted | 68.58 | 21.90 | 5/5 | 6858 | 0.88 | 通过 |
| 轻扰动 | [X2](joint-mild-x2/joint-audit.json) | frontiers_exhausted | 84.16 | 53.64 | 4/4 | 8416 | 0.87 | 通过 |
| 轻扰动 | [Z2](joint-mild-z2/joint-audit.json) | budget | 120.00 | 27.70 | 6/6 | 12000 | 0.92 | finish_supported six_decisions |
| 组合扰动 | [W3](joint-combo-w3/joint-audit.json) | frontiers_exhausted | 102.37 | 22.50 | 4/5 | 10237 | 0.84 | arrival panel |
| 组合扰动 | [X3](joint-combo-x3/joint-audit.json) | budget | 120.00 | 70.94 | 6/6 | 12000 | 0.90 | finish_supported six_decisions panel |
| 组合扰动 | [Z3](joint-combo-z3/joint-audit.json) | budget | 120.00 | 94.30 | 7/7 | 12000 | 0.95 | finish_supported six_decisions panel |
