# MARL_NS3 v3.1.0 · 三机器人协同探索与无线通信

2026 年 12 月 26 日，项目整体定版。标签 `MR3-PROJECT-v3.1.0` 固定导航、通信实现、实验分析工具、逐轮结果与阶段报告。单 AP 的默认配置为 [Light v1.0.0](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/docs/releases/stage-v3-light-v1.0.0.md)，组件标签 `MR3-STAGE-V3-LIGHT-v1.0.0` 另行保留。

## 版本内容

- **三车协同探索**。三台 Waffle 在 Gazebo 中通过 ROS 2、SLAM Toolbox 和 Nav2 执行任务。中央使用 F1+A2+C0，每 5 仿真秒分配一次。保留固定 PPO 和既有导航对照。
- **无线通信**。跨端业务经 ns-3.40 TCP/Wi-Fi 交付。单 AP 支持常规与同频竞争，双 AP 切换、短时遮挡、衰减及人工延时与丢帧分别保留独立入口和结果。
- **通信量优化**。四类栅格逐帧无损压缩。Light 额外省去纯车轮 TF 上行，普通进度反馈按车限频至 10 Hz，当前任务首条反馈和恢复次数变化立即转发。保留目标、结果、取消、定位及保护消息。
- **可核查的实验记录**。[阶段总报告](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/EXPLORATION_COMMUNICATION_REPORT.md)串联导航选型、通信干预、分配、运动与实时性。[实验索引](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/results/README.md)保留原始失败、补测、未达和独立复核的判定。下载附件 `compare.html` 后可离线逐拍查看三车目标。

## 实测结果与边界

| 比较 | 结论 |
|---|---|
| [原始载荷与逐帧压缩](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/results/tb-traffic/README.md) | 18 个合格窗口内，同一批业务报文的 MR3 等价流量从 47.29 降至 4.27 Mbit/s，减少 90.98%。不含无线重传和协议栈开销。 |
| [仅压缩与 Light](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/results/tb-light/README.md) | 三图各三个种子，36 次主试验和 2 次独立补测。常规与同频竞争下，Light 进一步节省 28.19% 和 27.23% 的业务流量。T98 限制均时分别增加 5.24 和 0.49 仿真秒。 |
| [分配机制重算](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/results/tb-allocation/README.md) | 112 拍原始决策全部复现。仅让中央晚 0.30、0.50、5 秒使用融合图，分别有 4、7、47 拍改变选择。 |

两次节流实验的分母不同，不能直接相加。当前证据不保证任务用时等效、端到端硬实时或实车安全。此次发布不启动新实验，也不更改实车配置。

## 使用与复现

从项目根目录运行 `/usr/bin/python3 -B -m tools.tb_light --help` 查看参数。新单 AP 工单显式指定 `--arm good` 或 `--arm load:240`，省略配置即为 Light。仅压缩对照指定 `--profile compact`。已有工单遵循封存配置与源码绑定。

[单 AP 入口](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/tools/tb_light/README.md) · [双 AP 入口](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/tools/tb_roam/README.md) · [环境与本机依赖](https://github.com/Breeze-by/MARL_NS3/blob/MR3-PROJECT-v3.1.0/docs/LOCAL_ENVIRONMENT.md)

GitHub 源码归档包含版本化源码、模型、配置、场景、选定证据与报告。完整 ROS 根文件系统、本机构建产物、原始录包和逐帧运行目录保留在实验主机。报告中指向这些目录的链接仅在保有原始记录的工作区内可用。
