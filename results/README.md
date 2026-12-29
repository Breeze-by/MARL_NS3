# 实验结果

**[项目 v3.2.0](../docs/releases/project-v3.2.0.md) 将新单 AP 工单的决策周期和新目标有效期统一为 1 仿真秒。** 用 [`tools.tb_light`](../tools/tb_light/README.md) 建单时明确选 `--arm good` 或 `--arm load:240`。默认配置为 `light`，仅显式对照使用 `--profile compact`。本批周期实验只测了常规 Wi-Fi 的 `light`。双 AP 与实车配置不变。

[Waffle v3 安全修订 v2.3.0](../docs/releases/stage-v3-safe-v2.3.0.md) 固定 F1 + A2 + C0。[D0 本地网关入口](../tools/tb_t98/README.md)默认每 5 仿真秒分配一次，可选 2 仿真秒。C1、C2 已暂停，旧配置与计划按原协议复现。

截至十图确认的研究脉络见[三台 TurtleBot3 Waffle 的协同探索与导航底座研究总报告](../NAVIGATION_BASE_REPORT.md)。下表按原批次列出可复查的详细记录。

表内的批次 ID 对应 `local-runs/` 中的本机原始记录。指向原始数据的链接仅在保留相应记录的工作区可用。各批次沿用自己的运行条件和评价口径。

| 用途 | 结果入口 | 简况 |
| --- | --- | --- |
| 全队决策周期从 0.1 秒到 1 秒 | [三图十档实测](tb-rate/README.md) · [矩阵图](tb-rate/rate.png) · [40 轮逐单表](tb-rate/summary.csv) | 0.25 倍仿真速度，16 轮合格，12 轮全程守时。1 秒组有 5/9 轮合格且守时。 |
| 历史 5 秒周期下的压缩与反馈减发 | [在线计时、1 倍速主机回放和 18 对任务结果](tb-light/README.md) · [Light v1.0.0](../docs/releases/stage-v3-light-v1.0.0.md) | 两组均无损压缩。额外减发降低业务流量约 27%–28%，未证实任务耗时等效。 |
| 减少三车通信量 | [业务清点、无损压缩及减发预算](tb-traffic/README.md) · [单 AP 入口](../tools/tb_compact/README.md) | 同批报文 47.29 → 4.27 Mbit/s，18 个合格窗口含 4 次补测。未启用减发。 |
| 汇报本阶段工作，核对通信与分工 | [阶段总报告](../EXPLORATION_COMMUNICATION_REPORT.md) · [任务分配分析](tb-allocation/README.md) · [交互对照](tb-allocation/compare.html) | 原状态 112 拍全部复现，仅让中央融合图延后 0.30、0.50、5 秒，分别有 4、7、47 拍改变选择。 |
| 原生 Wi-Fi 拥塞、短时遮挡和跨 AP 切换 | [三图九种子运动与交付证据](tb-wifi-motion/README.md) · [切换逐车轨迹统计](tb-wifi-motion/dual/incident-motion.csv) | 45 个计划位置和 11 次独立补测，区分运动、业务缺口与可比成绩。 |
| 上行地图额外延迟 5 仿真秒 | [三图九对与失败记录](tb-hold-delay/README.md) · [逐轮表](tb-hold-delay/attempts.csv) | 两组均继续用最后实收地图。含工程补测，延时组七对更慢、两对更快。 |
| 旧信息如何影响决策和运动 | [丢帧与短断链验收](tb-hold/README.md) · [仿真入口](../tools/tb_hold/README.md) | 实际旧图派单、超龄期间非零速度指令、恢复和两个失败记录 |
| Wi-Fi 入网、放行与实验设计修订 | [验收记录](tb-wifi/README.md#7-12-月-23-日复核与修订) · [删失分析](tb-wifi/censored.csv) · [排程和复核](../tools/tb_wifi/README.md) | 新版按 R92 步内插值入网，各车独立放行，统一预热 3 仿真秒。三版结果分开报告。 |
| Wi-Fi 时间同步精度 | [四档对照](tb-sync/README.md) · [对照图](tb-sync/timing.png) · [逐轮结果](tb-sync/intervals.csv) | `tbsync22` 离线回放 56 个原无线窗口。相对 10 ms，保留网关到达间隔后，正常、同频拥挤、弱信号三组的 MAC 重试占比分别变化 −8.54、+0.14、−7.08 个百分点。 |
| Waffle v3 原生 ns-3.40 Wi-Fi | [无线与 D0 对照](tb-wifi/README.md) · [单包追踪](tb-wifi/packet.html) · [抓包与重放](tb-wifi/proof/README.md) · [复核](../tools/tb_wifi/README.md) | `tbw22` 首次 80 轮，另补测 5 轮。含有效补测，中央 T98 达标数 / 有效轮数为 D0 20/20、常规无线 18/19、同频竞争 19/19、额外衰减 18/18。失败记录另列。 |
| Waffle 通信修订版复测 | [固定时延、抖动和丢包简报](tb-comm-stable/README.md) · [逐轮数据](tb-comm-stable/attempts.csv) · [两种口径汇总](tb-comm-stable/summary.csv) | `tbre21` 首次 40 轮中 32 轮完成、7 轮工程失败、1 轮保护中断。7 次独立补测均完成。单程 0.30 仿真秒下，地图和路线丢弃概率设为 30% 时，4 组平均多用 9.10 秒。 |
| Waffle 仿真时钟下的通信干预 | [固定延迟、抖动与消息缺失](tb-comm/README.md) · [逐轮数据](tb-comm/attempts.csv) · [分档汇总](tb-comm/summary.csv) | `tbcom21` 正式 40 轮中 35 轮合格，33 轮达 T98。单程 0.50 仿真秒相对 0 秒，四组 T95 均晚，T98 两快两慢。另列 1 轮补测对照。 |
| Waffle 单程通信延迟 | [两图六档对照](tb-delay/README.md) · [逐轮数据](tb-delay/attempts.csv) · [分档汇总](tb-delay/summary.csv) | `tbdelay20` 的 24 轮中 23 轮合格且达到 T98，保留一次 Gazebo 退出异常。500 ms 相对 0 ms 四组回执均变慢，T98 三快一慢。 |
| Waffle 2 秒与 5 秒节拍对照 | [四图三种子与修复验证](tb-cadence/README.md) · [逐轮记录](tb-cadence/attempts.csv) | D0 串行配对。原 12 对中 7 对可比较，T98 各达 6 对。后续问题种子的修复验证分版单列。 |
| Waffle v3 隔离通信 | [定版说明](../docs/releases/stage-v3-communication-v1.0.0.md) · [工程复测与逐流统计](navigation-stage-v3-communication/README.md) | D0 本机 TCP 网关，三车独立域。保留四轮工程记录，最终工单通过连续性与退出审计。 |
| Waffle 通行预约与恢复（已暂停） | [固定与探索先导](exploration-exp08/README.md) · [压力先导](exploration-exp08/pressure.md) | 固定通行工程退出 8/8，研究验收 5/8。未知地图中，C2 核实一次严格交接，C1 未核实。正式 72 轮未启动。 |
| Waffle 三套配置十图确认 | [确认报告](tb-final/README.md) · [逐窗数据](tb-final/attempts.csv) · [共同区组](tb-final/summary.csv) · [复现](../tools/tb_final/README.md) | `tbfinal16` 在三方可评价的 32 组中，F0A0、F1A1、F1A2 均固定 C0，依次达标 26、27、30 次，平均限制用时 68.44、64.14、59.77 仿真秒。该批结果用于 v3 选型。保留 16 次启动失败、4 个缺测位置及[宿主可信度限制](../local-runs/tbfinal16/host-load-note.md)。 |
| Waffle 八种探索配置 | [四图三种子对照](tb-compare/README.md) · [折线挡墙复盘](tb-compare/zigzag.md) · [复现](../tools/tb_compare/README.md) | `tbcmp15` 的 96 个计划位置共启动 103 次，93 个可评价窗口中 85 个达到 T95，78 个双源监测合格。与当时默认的 F0 + A0 + C0 比，F0 + A2 + C0 在 11 对中 3 快 8 慢。F1 + A1 + C0 取得 12/12 达标，11 对中 6 快 5 慢，平均限制用时少 14.35 仿真秒，列为候选。 |
| Waffle 预约通行专项 | [十字与窄道 18 轮](tb-passage/README.md) · [复现](tb-passage/protocol.md#复现入口) | `tbpass15` 比较无预约、C1 与 C2。十字六轮预约均核实双车依序穿越和交还。窄道两种算法同序，六轮预约仅一轮完整通过。固定任务与探索 T95 分开计分。 |
| 传统探索配置冻结与回退 | [EXP-07 八图与重放](exploration-exp07/README.md) · [冻结清单](exploration-exp07/freeze.json) · [复现入口](../tools/exp07/README.md) | F0 + A0 + C0 保持默认，A2 为研究候选。历史 368 拍离线核验通过。首批重放严格验收 0/2，独立宿主流程诊断 2/2，保留原失败。 |
| 单种子逐图配对 | [EXP-06 五图结果与轨迹](exploration-exp06/README.md) · [复现与审计](../tools/exp06/README.md) | 复用三张开发图，另在三张正式图与两张留出图比较 A0、A2。11 次新增尝试含 h0 启动失败，10 个完整窗口中 9 个达中央 T95，仅环廊房间 r0 未达。o2 的 ROS 和 h0r 的两路接触记录有缺口。未调参，无多种子推断，F2 搁置。 |
| 目标分配的三图闭环扩展 | [EXP-05 三图结果](exploration-exp05/maps.md) · [复现入口](../tools/exp05/README.md#三图闭环扩展) | 13 次尝试含 w0 启动失败。12 个完整窗口中 11 个达中央 T95，p3 未达。A0 在折线挡墙、宽门房间最先达标，A2 在柱廊最先达标。w0r 原生接触监测和 w1 的 ROS 接触监测有缺口。每图一个配对种子，未开展 EXP-06 正式多种子评测。 |
| 目标分配的离线与紧凑 Rooms H1.1 先导 | [EXP-05 同拍分配对照](exploration-exp05/README.md) · [Rooms 闭环先导](exploration-exp05/README.md#rooms-闭环先导) · [复现入口](../tools/exp05/README.md) | 2026-12-12，A1、A2、A3 三轮均合格，中央 T95 分别为 115.11、92.76、95.31 仿真秒，末次有效覆盖 95.85%、99.89%、99.89%。两路接触监测完整且未见接触。单图同种子各一轮，保留 F0/A0 默认对照。 |
| 传统探索阶段的前沿候选 | [EXP-04 四图对照及 Rooms 先导](exploration-exp04/README.md) · [复现入口](../tools/exp04/README.md) | F0 保持默认，F1 达中央 T95 用时 94.22 仿真秒，保留为独立对照。F2 首测受阻，无有效覆盖样本。等价加速复测 f2b 首目标不同，全窗合格，ROS 与原生监测未见接触，末覆盖 87.75%，未达 T90 或 T95。EXP-04 已收尾，F2 搁置。 |
| 传统探索阶段的多机器人路径协调 | [EXP-03 固定任务](exploration-exp03/README.md) · [Rooms 初测](exploration-exp03/follow-path.md#rooms-收尾) · [断续停车修复](exploration-exp03/follow-path.md#rooms-断续停车修复) | Rooms 的 r01–r06 未核实穿越。修复后的同种子 r07、r08 各核实一次过门及清空释放，中央 T95 分别为 87.75、79.24 仿真秒。 |
| 传统探索阶段的碰撞、互阻与死锁专项 | [EXP-02 接触标定和通行结果](exploration-exp02/README.md) | ROS 直连 A0，冻结导航底座 v2。接触标定、固定目标通行和原探索策略复现分开记录。 |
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
