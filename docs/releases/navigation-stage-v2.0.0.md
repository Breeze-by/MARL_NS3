# 阶段导航底座 v2.0.0

本版冻结后续通信实验的三机导航基线。**默认使用阶段导航底座 v2（`base26-v2`）和 `room-observed-gain-rate-v1` 确定性简单规则。** 固定 PPO v1.1.0 保留为可单独选择的备选研究路线。发布标签为 `MR3-NAVIGATION-STAGE-v2.0.0`。[定版测试报告](../../results/navigation-stage-v2/navigation-freeze-test-report.md) · [冻结配置](navigation-stage-v2.0.0/NAVIGATION_PROFILE.json)

## 冻结内容

| 项目 | 配置 |
| --- | --- |
| 首选场景 | 宽门隔断房间 `Rooms6101-Wide-v1`。12 个门洞净宽 2.05 m，三机分散起步，最近间距 7.74 m。 |
| 第二场景 | 宽通道交替挡墙 `Zigzag-Baffle-Wide-v1`。五个开口宽 2.30–2.60 m，最近起步间距 5.22 m。 |
| 补充场景 | 侧龛柱廊 `pillar-pocket-gallery`。可用于衔接历史通信研究。 |
| 导航 | V4 共享地图切换、原 Nav2 与保护参数、`room-counterflow-v1` 同拍路线协调。SLAM 自动回环关闭，保留雷达扫描匹配和定位跳变保护。 |
| 评价 | 120 仿真秒自主窗口，以中央地图质量有效 T95 为覆盖完成指标，分别记录工程资格与停止结果。 |

[默认选点源码](../../net01/navigation_stage/plain_bootstrap.py) · [PPO 备选源码](../../net01/navigation_stage/ppo_bootstrap.py) · [固定模型](../../policy/checkpoint-00512.pt) · [SLAM 启动入口](../../net01/navigation_stage/continuous_slam_launch.py)

## 验收证据

ROS 直连 A0 下，三张图各四个独立种子。简单规则 **12/12** 达到中央 T95，范围 **37.99–90.51 仿真秒**，12 轮都一次启动并通过工程与停止检查。固定 PPO 使用相同地图、起点和种子随后复跑，**11/12** 达标。PPO 在两组更快，按 120 秒窗口限制计时平均多用 **11.49 仿真秒**。挡墙上的一次 PPO 未达保留实际空值。 [24 轮紧凑证据](navigation-stage-v2.0.0/EVIDENCE.json) · [逐图覆盖曲线](../../results/navigation-stage-v2/README.md) · [PPO 配对图](../../results/navigation-stage-v2/ppo-comparison.md)

## 运行范围

发布包含地图与位姿、两条选点入口源码、配置片段和证据汇总。选点入口是已验收的本机 HQ 源码副本。原工单、启动包装、原始数据和构建产物留在工作站；执行仍依赖本机 ROS/Gazebo、原生网络组件和按运行工单绑定的现有环境。配置片段用于定位定版内容，实际执行依照本机工单。 [本机环境](../LOCAL_ENVIRONMENT.md) · [A0 实跑入口和证据](../../results/navigation-stage-v2/README.md)

本版通过 **A0 导航验收**。后续四路接线需让 A0、D0、D500、B 实际使用这套导航配置，并核对融合图下行和 Nav2 路径上行。旧 q418 演示和房间／柱廊四路结果按原 V4 批次引用。原 `MR3-NS3-INTEGRATION-v2.0.0` 标签仍标识上一套发布导航参考。 [四路研究方法](../COMMUNICATION_CAUSAL_REVIEW.md) · [上一套发布](ns3-integration-v2.0.0.md)
