# 实验结果

这里集中存放当前实验的可读结果。表内的批次 ID 对应 `local-runs/` 中的本机原始记录。各批次沿用自己的运行条件和评价口径。

| 用途 | 结果入口 | 简况 |
| --- | --- | --- |
| 阶段导航 v2 四路通信 | [发布说明](../docs/releases/stage-v2-communication-v1.0.0.md) · [简单规则与固定 PPO 联合报告](navigation-stage-v2-communication/README.md) · [先导验收](navigation-stage-v2-communication/pilot.md) | `Rooms6101-Wide-v1` 先导四轮达中央 T95，另保留一次 A0 自主前启动失败。五组同种子配对中，简单规则 20/20、固定 PPO 20/20 达标。PPO 在 20 对中 16 对较慢。联合报告含三车达标前及完整窗口的逐轮行驶距离。 |
| 已批准的阶段导航基线 | [定版测试报告](navigation-stage-v2/navigation-freeze-test-report.md) · [导航验收与曲线](navigation-stage-v2/README.md) · [发布说明](../docs/releases/navigation-stage-v2.0.0.md) | `base26-v2` 使用确定性 `room-observed-gain-rate-v1`。`Rooms6101-Wide-v1` 为主图，`Zigzag-Baffle-Wide-v1` 为第二图，侧龛柱廊作补充。原 ROS 直连 A0 验收 12/12 达到中央 T95，发布标签为 `MR3-NAVIGATION-STAGE-v2.0.0`。 |
| 同一导航底座上比较 PPO 和简单规则 | [v2 的 PPO 配对实跑](navigation-stage-v2/ppo-comparison.md) | 沿用原种子和导航配置，PPO v1.1.0 达标 11/12，确定性规则达标 12/12。PPO 保留为备选研究对照，运行时不切换到 PPO。 |
| 简单规则换地图后表现如何 | [五地图三种子复验](plain-selector-multimap/README.md) | 15 轮全部合格，10 轮达标。分岔走廊与侧龛柱廊各 3/3，交替挡墙走廊 0/3。 |
| 防止同批派车路线交会，比较 PPO 与简单分配 | [房间通行协调与目标分配](room-coordination/README.md) | 九轮合格。共同协调配置下，简单规则 3/3 达标，固定 PPO 1/3。 |
| 房间在 ROS 直连下为何未达 95% | [房间直连导航诊断与修复](rooms-direct-navigation/README.md) | 候选与起点连通有定向修复。六组独立 V2 配对中原版 4/6、修复版 3/6 达标。 |
| Wi-Fi 路径的既往房间表现能否重现 | [房间与侧龛柱廊四路对照](rooms-pillar-communication/README.md) | 2026 年 11 月 22–23 日，64 个合格窗口，52 个达标。两图各 8 对，B 相对 D0 均为 4 对较慢、4 对较快。 |
| 四种通信方式如何影响 V4 导航 | [V4 四种通信方式对照](ns3-v4-four-transport/README.md) | 走廊、房间各两个配对物理种子，共 16 个合格窗口，13 个达到中央 T95。 |
| 新布局下机器人卡在哪里 | [ROS 直连导航诊断](navigation-diagnostics/README.md) | 最新两组成对实跑中，交替挡墙走廊两次均未达，侧龛柱廊的试验配置较早达标。 |
| 既有 NS-3 集成发布的 V4 参考 | [v2.0.0 ROS 直连定版](../docs/releases/ns3-integration-v2.0.0.md) · [定版逐轮证据](../docs/releases/ns3-integration-v2.0.0/EVIDENCE.json) | 三图各两个有效自主窗口，5/6 达标，另保留一次自主开始前的启动失败。 |

**T95** 是本批预设时限内，中央质量有效地图首次覆盖至少 95% 的相对仿真时间。`未达` 表示给定窗口有有效评价数据但未达到阈值。原始数据缺失、无有效样本及启动或工程失败各按本批记录处理。一个合格窗口也可能未达标。

本机渲染交付位于 `results/local-materials/`，包括[四种通信方式对比图表汇总 PDF](<local-materials/四种通信方式对比图表汇总-20261118/四种通信方式对比图表汇总.pdf>)。

采集端日志、消息记录、轨迹与已使用的 READY 工单继续在 `local-runs/`。结果页链接到原件，部分链接需要原工作站上的本机数据。更早的验证、失败和研究过程见[归档入口](../archive/README.md)。
