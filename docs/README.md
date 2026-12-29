# 项目文档

**[项目 v3.2.0](releases/project-v3.2.0.md) 的新单 AP 工单固定每 1 仿真秒决策一次，新目标有效期同为 1 仿真秒。** [`tools.tb_light`](../tools/tb_light/README.md) 要求指定 `--arm good` 或 `--arm load:240`。默认配置为 `light`，完整上行对照显式指定 `--profile compact`。双 AP 入口及实车配置不变。

[Waffle v3 安全修订 v2.3.0](releases/stage-v3-safe-v2.3.0.md) 保留[导航底座 v3.0.0](releases/navigation-stage-v3.0.0.md) 的 F1 + A2 + C0。[D0 本地网关入口](../tools/tb_t98/README.md)的[分配周期](../results/tb-cadence/README.md)默认 5 仿真秒，可选 2 仿真秒。C1、C2 已暂停，旧配置与计划按原协议复现。

| 我想了解 | 入口 |
| --- | --- |
| 当前单 AP 工单的设置和实测边界 | [项目 v3.2.0](releases/project-v3.2.0.md) · [常规 Wi-Fi 的 40 轮决策周期实验](../results/tb-rate/README.md) |
| 历史 5 秒工单与通信实验 | [项目 v3.1.0](releases/project-v3.1.0.md) · [Light v1.0.0](releases/stage-v3-light-v1.0.0.md) · [阶段总报告](../EXPLORATION_COMMUNICATION_REPORT.md) |
| 为什么从探索覆盖率转向研究协作中的信息时效 | [研究转折点：从联合探索到协同运输](RESEARCH_PIVOT.md) |
| 项目是什么，机器人怎么协作 | [图文导读](PROJECT_GUIDE.md) |
| 哪些信息能预设，哪些必须通过网关 | [隔离通信 v1.0.0](releases/stage-v3-communication-v1.0.0.md) · [中央和三台机器人的通信结构与内容](WAFFLE_V3_COMMUNICATION.html#gateway) |
| Waffle 仿真迁移到麦克纳姆轮底盘和 MID-360 时需要改什么 | [仿真与实机部署差异](WAFFLE_TO_MECANUM_MID360.md) |
| 现在用的版本、最新实验结果和主要缺口 | [当前状态](CURRENT_STATUS.md) |
| 核查已暂停的通行预约研究 | [EXP-08 探索先导及 S02 未通过原因](../results/exploration-exp08/README.md) · [预登记研究计划](EXP08_COORDINATION_STUDY.md) |
| 下一轮如何比较通信条件 | [通信因果审查](COMMUNICATION_CAUSAL_REVIEW.md) |
| 在本机开 Gazebo 和 RViz、查看和停止演示 | [本机演示](DEMO.md) |
| 核对或重建依赖 | [运行说明](SETUP.md) · [本机环境清单](LOCAL_ENVIRONMENT.md) |
| 历史策略来源与 V4 导航版本 | [v1.1.0 原行为合同](BEHAVIOR_CONTRACT.md) · [v2.0.0 导航参考](releases/ns3-integration-v2.0.0.md) |
| 查实验、图表和逐轮数据 | [结果索引](../results/README.md) |

本机开题材料、演示录像和文献存放于 `docs/local-materials/`，下列路径仅在原工作区可用。

- [开题报告原稿](<local-materials/研究生开题报告/多机器人协作探索无线通信研究开题报告.md>)和原配套插图
- [论文与参考资料](<local-materials/论文与参考资料/>)
- [走廊三机演示录像](<local-materials/demo/走廊三机器人探索_ROS直通_同步演示.gif>)

历史技术设计、发布说明与报告按原日期阅读。[归档与恢复](../archive/README.md)
