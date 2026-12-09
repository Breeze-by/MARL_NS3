# 阶段导航 v2 四路通信 v1.0.0

发布标签为 `MR3-STAGE-V2-COMMUNICATION-v1.0.0`，发布分支为 `main`。本版收录 2026 年 12 月 7–8 日在宽门隔断房间 `Rooms6101-Wide-v1` 完成的四路接线先导和两种选点的五种子配对测试。导航沿用 `base26-v2`，默认使用 `room-observed-gain-rate-v1` 确定性简单规则。固定 PPO v1.1.0 使用原有权重、701 维观测和确定性 CPU 推理，作为显式选择的研究对照。[导航定版](navigation-stage-v2.0.0.md) · [联合结果](../../results/navigation-stage-v2-communication/README.md)

## 四路接线与先导验收

| 条件 | 跨端业务路径 | 先导中央 T95（仿真秒） |
| --- | --- | ---: |
| A0 | 同域 ROS 2 DDS 直连 | 51.52 |
| D0 | 跨域本地 FIFO 代理，额外持留 0 ms | 41.79 |
| D500 | 同一 FIFO 代理，每向额外持留 500 真实毫秒 | 54.11 |
| B | 跨域网关与 ns-3 TCP/Wi-Fi | 44.22 |

先导用一个独立种子组，四轮都完成 120 仿真秒自主窗口、达到中央 T95 并通过停止和数据检查。另有一次 A0 在时钟协调器启动时超时，当时 Gazebo 尚未启动。该次尝试保留为自主前启动失败，T95 无值。同配置和种子的独立工单 `a0s` 随后完成 A0 窗口。B 的三车融合导航图下行和实际 Nav2 路径上行分别有 822/822 和 670/670 条匹配投递，具备 ns-3 原生收件和目的端发布记录。[先导报告与失败记录入口](../../results/navigation-stage-v2-communication/pilot.md)

## 简单规则与固定 PPO 配对

五组种子各跑 A0、D0、D500、B，两种选点共 40 个完整窗口。两批匹配房间、三车起点、Gazebo 和 ns-3 种子、链路顺序、导航配置及 120 仿真秒窗口，共用候选、联合掩码、路线协调、SLAM/Nav2 和安全设置。简单规则先整批运行，固定 PPO 随后按相同顺序复跑，选点与批次时段相伴。[简单规则测试](../../results/navigation-stage-v2-communication/simple-five.md) · [逐轮配对证据](../../results/navigation-stage-v2-communication/README.md#40-轮逐轮证据)

| 条件 | 简单规则达标 | 简单规则平均 T95（仿真秒） | 固定 PPO 达标 | 固定 PPO 平均 T95（仿真秒） |
| --- | ---: | ---: | ---: | ---: |
| A0 | 5/5 | 45.09 | 5/5 | 54.17 |
| D0 | 5/5 | 44.07 | 5/5 | 48.75 |
| D500 | 5/5 | 46.68 | 5/5 | 57.94 |
| B | 5/5 | 44.04 | 5/5 | 52.12 |

简单规则 20/20、固定 PPO 20/20 达到中央 T95。固定 PPO 在 20 对中 16 对较慢、4 对较快，四路等权平均多用 8.28 仿真秒。T95 从自主探索开始计时，取中央融合图首个质量有效且覆盖至少 95% 的实际样本。工程资格、任务达标和安全停止均有独立记录。[策略配对图与机器可读汇总](../../results/navigation-stage-v2-communication/README.md#中央覆盖与达标时间)

![各通信条件下简单规则与固定 PPO 的同种子 T95](../../results/navigation-stage-v2-communication/policy-comparison/paired-t95.png)

三台车在每轮达标前都有位移记录。按 `tb1`、`tb2`、`tb3` 顺序，完整窗口平均路程为简单规则 **12.38、11.23、10.95 米**，固定 PPO **14.45、15.39、14.94 米**。两种选点的达标前最短单车路程分别为 **1.11 米**和 **0.95 米**。路程由 Gazebo 平面轨迹累加得到，可与地图和轨迹一起用于判断三车实际分工。[三车达标前与完整窗口逐轮路程](../../results/navigation-stage-v2-communication/README.md#三台机器人的实际运动距离)

## 证据边界

五种子比较限于 `Rooms6101-Wide-v1`。在每种选点内部，D500 相对 D0 的平均 T95 增幅为简单规则 2.61 仿真秒、固定 PPO 9.19 仿真秒。B 相对 D0 的平均差分别为 −0.03 和 +3.37 仿真秒，两个策略下均有配对更快也有配对更慢。B−D0 包含整条传输路径的差异。跨地图泛化、固定 PPO 的普遍优势和单一射频因素的影响均未由这批证据确立。原 A0 导航定版及早期 V4 结果按各自批次引用。[通信因果审查](../COMMUNICATION_CAUSAL_REVIEW.md) · [历次结果](../../results/README.md)

## 运行交接

仓库提供四路运行入口、该批执行与分析源码以及紧凑结果。历史运行配置由归档 READY 工单和已绑定的 ROS 2/Gazebo 与原生运行环境确定。重算历史结果还需要原 ROS bag 等评价输入。原始记录的恢复位置为 `local-runs/stage-v2-transport/`（先导）、`local-runs/stage-v2-transport-five/`（简单规则）、`local-runs/stage-v2-transport-ppo/`（固定 PPO）。原始失败、日志及运行产物沿用各自记录。此次交付汇总既有运行，新增实跑、训练或 NET-02 需单独授权。[运行交接与恢复说明](../../tools/stage-v2-communication/README.md) · [本机运行依赖](../LOCAL_ENVIRONMENT.md)
