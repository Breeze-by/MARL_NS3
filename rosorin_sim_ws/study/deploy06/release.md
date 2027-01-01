# 三车联合验收 · release

[预定工单](release.csv) · [完整字段](release-results.csv) · [上一轮对照](../deploy05/deployments.csv)

| 组别 | 工程及 T98 | 自主结束 | 结束证据和覆盖达标 | 控制守时 | 实停 ≤10 cm | 严格通过 |
|---|---:|---:|---:|---:|---:|---:|
| 常规 | 9/9 | 8/9 | 8/9 | 9/9 | 49/49 | 8/9 |
| 轻扰动 | 3/3 | 2/3 | 2/3 | 3/3 | 11/14 | 2/3 |
| 组合扰动 | 3/3 | 1/3 | 1/3 | 3/3 | 14/14 | 0/3 |
| 本批合计 | 15/15 | 11/15 | 11/15 | 15/15 | 74/77 | 10/15 |
| 原 field | 11/15 | 3/15 | 3/15 | 6/15 | 53/55 | 1/15 |

超时、受阻、启动失败均留在分母。成功停点包括回撤，取消、中止和旋转单列于原始记录。额外的时钟和快照检查只在本批启用。

| 组别 | 工单 | 结束原因 | 用时 s | T98 s | 停点 | 同步步 | RTF | 严格验收未过项 |
|---|---|---|---:|---:|---:|---:|---:|---|
| 常规 | [W1](release-w1/joint-audit.json) | frontiers_exhausted | 81.55 | 19.12 | 5/5 | 8155 | 0.89 | 通过 |
| 常规 | [W2](release-w2/joint-audit.json) | frontiers_exhausted | 80.68 | 19.94 | 6/6 | 8068 | 0.90 | 通过 |
| 常规 | [W3](release-w3/joint-audit.json) | frontiers_exhausted | 77.69 | 20.00 | 5/5 | 7769 | 0.90 | 通过 |
| 常规 | [X1](release-x1/joint-audit.json) | frontiers_exhausted | 85.63 | 32.81 | 4/4 | 8563 | 0.91 | 通过 |
| 常规 | [X2](release-x2/joint-audit.json) | frontiers_exhausted | 56.04 | 33.00 | 4/4 | 5604 | 0.90 | 通过 |
| 常规 | [X3](release-x3/joint-audit.json) | budget | 120.00 | 31.90 | 4/4 | 12000 | 0.93 | finish_supported six_decisions |
| 常规 | [Z1](release-z1/joint-audit.json) | frontiers_exhausted | 108.42 | 91.17 | 7/7 | 10842 | 0.98 | 通过 |
| 常规 | [Z2](release-z2/joint-audit.json) | frontiers_exhausted | 103.94 | 76.10 | 8/8 | 10394 | 0.95 | 通过 |
| 常规 | [Z3](release-z3/joint-audit.json) | frontiers_exhausted | 106.22 | 74.69 | 6/6 | 10622 | 0.98 | 通过 |
| 轻扰动 | [W2](release-mild-w2/joint-audit.json) | blocked | 93.84 | 22.22 | 2/5 | 9384 | 0.91 | finish_supported six_decisions arrival |
| 轻扰动 | [X2](release-mild-x2/joint-audit.json) | frontiers_exhausted | 50.42 | 32.37 | 4/4 | 5042 | 0.91 | 通过 |
| 轻扰动 | [Z2](release-mild-z2/joint-audit.json) | frontiers_exhausted | 72.33 | 48.51 | 5/5 | 7233 | 0.97 | 通过 |
| 组合扰动 | [W3](release-combo-w3/joint-audit.json) | frontiers_exhausted | 69.19 | 19.50 | 5/5 | 6919 | 0.91 | full_quality panel |
| 组合扰动 | [X3](release-combo-x3/joint-audit.json) | budget | 120.00 | 36.30 | 3/3 | 12000 | 0.93 | finish_supported six_decisions panel |
| 组合扰动 | [Z3](release-combo-z3/joint-audit.json) | budget | 120.00 | 93.10 | 6/6 | 12000 | 0.98 | finish_supported six_decisions panel |
