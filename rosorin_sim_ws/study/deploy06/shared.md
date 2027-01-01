# 三车联合验收 · shared

[预定工单](shared.csv) · [完整字段](shared-results.csv) · [上一轮对照](../deploy05/deployments.csv)

| 组别 | 工程及 T98 | 自主结束 | 结束证据和覆盖达标 | 控制守时 | 实停 ≤10 cm | 严格通过 |
|---|---:|---:|---:|---:|---:|---:|
| 常规 | 8/9 | 6/9 | 6/9 | 8/9 | 41/41 | 5/9 |
| 轻扰动 | 3/3 | 3/3 | 3/3 | 3/3 | 14/14 | 3/3 |
| 组合扰动 | 3/3 | 2/3 | 2/3 | 3/3 | 17/20 | 0/3 |
| 本批合计 | 14/15 | 11/15 | 11/15 | 14/15 | 72/75 | 8/15 |
| 原 field | 11/15 | 3/15 | 3/15 | 6/15 | 53/55 | 1/15 |

超时、受阻、启动失败均留在分母。成功停点包括回撤，取消、中止和旋转单列于原始记录。额外的时钟和快照检查只在本批启用。

| 组别 | 工单 | 结束原因 | 用时 s | T98 s | 停点 | 同步步 | RTF | 严格验收未过项 |
|---|---|---|---:|---:|---:|---:|---:|---|
| 常规 | [W1](shared-w1/joint-audit.json) | frontiers_exhausted | 68.23 | 20.40 | 5/5 | 6823 | 0.90 | full_quality |
| 常规 | [W2](shared-w2/joint-audit.json) | wall_timeout | — | — | 0/0 | 未验证 | — | incomplete_bringup |
| 常规 | [W3](shared-w3/joint-audit.json) | budget | 120.00 | 21.41 | 6/6 | 12000 | 0.92 | finish_supported six_decisions |
| 常规 | [X1](shared-x1/joint-audit.json) | frontiers_exhausted | 62.73 | 31.40 | 4/4 | 6273 | 0.91 | 通过 |
| 常规 | [X2](shared-x2/joint-audit.json) | frontiers_exhausted | 56.10 | 32.87 | 4/4 | 5610 | 0.91 | 通过 |
| 常规 | [X3](shared-x3/joint-audit.json) | frontiers_exhausted | 50.31 | 31.37 | 3/3 | 5031 | 0.92 | 通过 |
| 常规 | [Z1](shared-z1/joint-audit.json) | frontiers_exhausted | 98.33 | 72.51 | 5/5 | 9833 | 0.98 | 通过 |
| 常规 | [Z2](shared-z2/joint-audit.json) | frontiers_exhausted | 110.02 | 89.70 | 8/8 | 11002 | 0.98 | 通过 |
| 常规 | [Z3](shared-z3/joint-audit.json) | budget | 120.00 | 50.08 | 6/6 | 12000 | 0.97 | finish_supported six_decisions |
| 轻扰动 | [W2](shared-mild-w2/joint-audit.json) | frontiers_exhausted | 79.33 | 20.77 | 4/4 | 7933 | 0.92 | 通过 |
| 轻扰动 | [X2](shared-mild-x2/joint-audit.json) | frontiers_exhausted | 56.43 | 32.79 | 4/4 | 5643 | 0.91 | 通过 |
| 轻扰动 | [Z2](shared-mild-z2/joint-audit.json) | frontiers_exhausted | 103.81 | 83.08 | 6/6 | 10381 | 0.98 | 通过 |
| 组合扰动 | [W3](shared-combo-w3/joint-audit.json) | frontiers_exhausted | 99.09 | 22.64 | 6/7 | 9909 | 0.92 | arrival panel |
| 组合扰动 | [X3](shared-combo-x3/joint-audit.json) | frontiers_exhausted | 100.10 | 40.21 | 6/6 | 10010 | 0.92 | panel |
| 组合扰动 | [Z3](shared-combo-z3/joint-audit.json) | blocked | 105.91 | 89.03 | 5/7 | 10591 | 0.96 | finish_supported six_decisions arrival panel |
