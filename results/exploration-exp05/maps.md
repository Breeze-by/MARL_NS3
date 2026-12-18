# EXP-05 多图闭环先导

**13 次物理尝试获得 12 个完整窗口，11 个达到中央 T95。** 折线挡墙与宽门房间均由 A0 最早达到 95% 覆盖。侧龛柱廊中 A2 用时 47.84 秒，A1 用时 49.14 秒，A0 用时 87.78 秒，A3 截止时覆盖 93.83%。每张图只有一组起点和种子，这些结果用于比较同图表现，不能据此给出泛化排名。

[预登记](../../NEXT_STAGE_EXPLORATION_PLAN.md) · [封存与复核命令](../../tools/exp05/README.md#三图闭环扩展) · [执行记录](../../local-runs/e05maps/execution.jsonl) · [逐拍与分车审计](../../local-runs/e05maps/audit/) · [紧凑 Rooms 单独对照](README.md#rooms-闭环先导)

三图各新跑 A0 联合收益率、A1 各车最近、A2 效用衰减、A3 线性匹配。图内固定三车起点、物理与网络种子、F0 候选、C0 协调和 ROS 直连传输，未安装紧凑 Rooms 专用的 H1.1 门洞租约。各轮从 G20 自主运行到 G140，时间指标自 G20 起算。覆盖达标后继续运行，表中里程、动作和等待均统计到窗口截止。

**读图方法。** 上排使用各轮真实场景的[静态投影](../../workspace/gz01/metrics.py)，叠加三车在仿真中的实测轨迹。浅橙区域由[中央接收记录](../../tools/analyze_t95_views.py)的末次合格地图还原，表示参考可达区中尚未正确标为自由的格子。图中场景和轨迹仅用于事后评价。下排曲线标出首次达到 T95 的时刻。AUC 按[原规则](../../tools/exp03/rooms_compare.py#L27-L45)对合格覆盖率作阶梯积分并除以 120 秒，要求有合格起点且相邻样本和尾段间隔不超过 2 秒。12 轮均可计算。

## 折线挡墙

[Zigzag-Baffle-Wide-v1](../../local-runs/e05maps/scenes/z0.json) 有 40,045 个参考可达格。A1 最早达到 90%，但从 90% 到 95% 又用了 12.40 秒。A0 从 90% 到 95% 只用了 1.25 秒。A3 的总里程最短，T95 比 A0 晚 14.87 秒。

![折线挡墙的四组轨迹与覆盖曲线，A0 首先达到 95%](maps-z.png)

| 工单与中央覆盖记录 | T90 秒 | T95 秒 | 末次有效覆盖 | AUC | 里程 tb1 / tb2 / tb3（m） | 合计 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [z0 · A0](../../local-runs/e05maps/post-exit/z0/T95/central_merged.csv) | 31.68 | 32.93 | 99.96% | 0.8908 | 13.18 / 9.75 / 16.13 | 39.06 |
| [z1 · A1](../../local-runs/e05maps/post-exit/z1/T95/central_merged.csv) | 30.32 | 42.72 | 99.94% | 0.8849 | 16.57 / 11.85 / 17.90 | 46.32 |
| [z2 · A2](../../local-runs/e05maps/post-exit/z2/T95/central_merged.csv) | 47.66 | 48.91 | 99.97% | 0.8653 | 17.42 / 14.04 / 16.54 | 48.00 |
| [z3 · A3](../../local-runs/e05maps/post-exit/z3/T95/central_merged.csv) | 32.74 | 47.80 | 99.86% | 0.8800 | 15.17 / 6.38 / 15.21 | 36.75 |

## 宽门房间

[Rooms6101-Wide-v1](../../local-runs/e05maps/scenes/w0r.json) 有 42,260 个参考可达格。四轮末覆盖均超过 99.8%。A0 的里程最短，达到 T95 后仍有 25 个车次选择等待。四臂合计 77 个 WAIT 全部出现在各自达到 T95 之后，因此不能用全窗等待次数解释本图的达标先后。

![宽门房间的四组轨迹与覆盖曲线，A0 补跑在 41.80 秒达到 95%](maps-w.png)

| 工单与中央覆盖记录 | T90 秒 | T95 秒 | 末次有效覆盖 | AUC | 里程 tb1 / tb2 / tb3（m） | 合计 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [w0r · A0](../../local-runs/e05maps/post-exit/w0r/T95/central_merged.csv) | 38.04 | 41.80 | 99.88% | 0.8338 | 9.95 / 8.52 / 8.27 | 26.74 |
| [w1 · A1](../../local-runs/e05maps/post-exit/w1/T95/central_merged.csv) | 43.01 | 46.71 | 99.81% | 0.8236 | 16.26 / 13.15 / 15.33 | 44.74 |
| [w2 · A2](../../local-runs/e05maps/post-exit/w2/T95/central_merged.csv) | 41.69 | 45.49 | 99.84% | 0.8271 | 12.80 / 12.11 / 10.34 | 35.25 |
| [w3 · A3](../../local-runs/e05maps/post-exit/w3/T95/central_merged.csv) | 41.70 | 51.31 | 99.81% | 0.8241 | 9.97 / 10.96 / 12.27 | 33.20 |

**启动失败单列。** [w0](../../local-runs/e05maps/w0/result.json) 在 G5.34 启动阶段退出，当时收件不齐，未进入自主窗口。[退出记录](../../local-runs/e05maps/execution.jsonl)标记为 `UNQUALIFIED_PRESERVED`，计入物理尝试，保留全部失败证据。按补登顺序在 p1 之后换用独立会话 2026123913，以原配置补跑 [w0r](../../local-runs/e05maps/ready/w0r.json)。宽门 A0 仅此一个完整窗口。

## 侧龛柱廊

[pillar-pocket-gallery](../../local-runs/e05maps/scenes/p2.json) 有 38,758 个参考可达格。A2 最早达到 T95，且 13 个目标全部成功。A3 行驶里程最短，全窗无 WAIT，17 个目标全部获接纳，却是唯一未达到 T95 的完整窗口。

![侧龛柱廊的四组轨迹和覆盖，A3 末图缺口集中在东侧上下两处](maps-p.png)

| 工单与中央覆盖记录 | T90 秒 | T95 秒 | 末次有效覆盖 | AUC | 里程 tb1 / tb2 / tb3（m） | 合计 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [p0 · A0](../../local-runs/e05maps/post-exit/p0/T95/central_merged.csv) | 70.16 | 87.78 | 99.84% | 0.7986 | 20.44 / 21.22 / 15.92 | 57.59 |
| [p1 · A1](../../local-runs/e05maps/post-exit/p1/T95/central_merged.csv) | 40.41 | 49.14 | 99.84% | 0.8524 | 21.52 / 6.45 / 16.44 | 44.42 |
| [p2 · A2](../../local-runs/e05maps/post-exit/p2/T95/central_merged.csv) | 40.20 | 47.84 | 99.87% | 0.8578 | 18.39 / 15.91 / 15.40 | 49.70 |
| [p3 · A3](../../local-runs/e05maps/post-exit/p3/T95/central_merged.csv) | 100.29 | 未达 | 93.83% | 0.7433 | 16.34 / 7.09 / 18.56 | 41.99 |

### p3 的东侧覆盖缺口

- **G35 的选择。** [控制器候选](../../local-runs/e05maps/p3/controller/allocation-events.jsonl)中，`tb3` 有东侧目标 (5.575, −1.425) m，局部路径成本 6.27 m。当时另外两车保留在途任务，[A3 选中](../../local-runs/e05maps/audit/p3.json)成本 4.27 m 的西南目标 (−3.875, −3.975) m。
- **连续三次取消。** `tb2` 在 G60、85、110 依次领取 (1.025, 4.025)、(1.075, 4.275)、(1.125, 4.525) m，相邻目标相距约 0.255 m。[进度保护](../../local-runs/e05maps/p3/controller/nav-progress-guard.json)在 20 秒检查窗口内测得位移约 0.214、0.070、0.181 m，均低于 0.50 m。[原动作记录](../../local-runs/e05maps/gains/p3.json)显示三次分别在 G81.16、106.12、131.25 取消。G135 新领东侧目标 (4.175, 2.425) m，截止未见终态。
- **末次合格图。** [G139.03 的中央图](../../local-runs/e05maps/p3/central-map-capture/000332.cdr)有 2,390 个参考可达格未覆盖，其中 2,337 格在 x > 4 m。已覆盖 36,368 格，距 95% 所需的 36,821 格还差 453 格，约 1.13 m²。[实际轨迹](../../local-runs/e05maps/p3/trajectories.csv)显示东侧访问滞后，现有记录无法确定早选东侧目标能否消除缺口。

## 从选点到终态

[动作审计](../../tools/exp05/audit.py)覆盖 276 个联合决策、828 个车次。原始意向与共同准入各选出 177 个目标，均实际请求并获接纳。共同准入只更换了 3 个车次的目标，分别在 w1 的 G100 更换两车、p2 的 G30 更换一车。其余车次包括 548 次保留在途任务和 103 次等待。接纳后 139 次成功、20 次取消、2 次中止、16 次到窗口截止仍无终态。

| 工单与逐拍审计 | 改选车次 | WAIT tb1 / tb2 / tb3 | 实派并接纳 | 成功 / 取消 / 中止 / 截止无终态 | 最小车间底盘净空 m | 接触监测合格流 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| [z0 · A0](../../local-runs/e05maps/audit/z0.json) | 0 | 0 / 3 / 0 | 15 | 7 / 5 / 0 / 3 | 1.949 | [双路](../../local-runs/e05maps/analysis-z0/summary.json) |
| [z1 · A1](../../local-runs/e05maps/audit/z1.json) | 0 | 0 / 1 / 0 | 14 | 10 / 3 / 0 / 1 | 0.307 | [双路](../../local-runs/e05maps/analysis-z1/summary.json) |
| [z2 · A2](../../local-runs/e05maps/audit/z2.json) | 0 | 0 / 3 / 0 | 15 | 11 / 2 / 0 / 2 | 0.365 | [双路](../../local-runs/e05maps/analysis-z2/summary.json) |
| [z3 · A3](../../local-runs/e05maps/audit/z3.json) | 0 | 0 / 6 / 0 | 14 | 9 / 3 / 0 / 2 | 1.290 | [双路](../../local-runs/e05maps/analysis-z3/summary.json) |
| [w0r · A0](../../local-runs/e05maps/audit/w0r.json) | 0 | 7 / 7 / 11 | 13 | 11 / 0 / 2 / 0 | 0.299 | [仅 ROS](../../local-runs/e05maps/analysis-w0r/summary.json) |
| [w1 · A1](../../local-runs/e05maps/audit/w1.json) | 2 | 1 / 4 / 0 | 16 | 15 / 1 / 0 / 0 | 0.578 | [仅原生](../../local-runs/e05maps/analysis-w1/summary.json) |
| [w2 · A2](../../local-runs/e05maps/audit/w2.json) | 0 | 7 / 8 / 9 | 13 | 13 / 0 / 0 / 0 | 0.780 | [双路](../../local-runs/e05maps/analysis-w2/summary.json) |
| [w3 · A3](../../local-runs/e05maps/audit/w3.json) | 0 | 9 / 9 / 5 | 13 | 13 / 0 / 0 / 0 | 0.965 | [双路](../../local-runs/e05maps/analysis-w3/summary.json) |
| [p0 · A0](../../local-runs/e05maps/audit/p0.json) | 0 | 0 / 0 / 1 | 16 | 13 / 0 / 0 / 3 | 0.525 | [双路](../../local-runs/e05maps/analysis-p0/summary.json) |
| [p1 · A1](../../local-runs/e05maps/audit/p1.json) | 0 | 0 / 0 / 2 | 18 | 13 / 3 / 0 / 2 | 0.513 | [双路](../../local-runs/e05maps/analysis-p1/summary.json) |
| [p2 · A2](../../local-runs/e05maps/audit/p2.json) | 1 | 2 / 5 / 3 | 13 | 13 / 0 / 0 / 0 | 0.529 | [双路](../../local-runs/e05maps/analysis-p2/summary.json) |
| [p3 · A3](../../local-runs/e05maps/audit/p3.json) | 0 | 0 / 0 / 0 | 17 | 11 / 3 / 0 / 3 | 0.350 | [双路](../../local-runs/e05maps/analysis-p3/summary.json) |

**接触证据按通道分开。** 10 轮的 ROS 与 Gazebo 原生接触监测均合格。另两轮各有一条合格流。[w0r 原生监听器](../../local-runs/e05maps/analysis-w0r/summary.json)因收包超时记录 0 包，仅 ROS 合格。该轮两次中止为 `tb2` 第 5 单（G100.36）和 `tb1` 第 4 单（G100.55）。[w1 的 ROS 监测](../../local-runs/e05maps/analysis-w1/summary.json)出现 0.20 秒采样间隔，仅原生流合格。所有合格流均未观察到监测范围内的非地面接触。未合格的通道不能用于排除接触，车间底盘净空也不代表车身与环境之间的最小距离。
