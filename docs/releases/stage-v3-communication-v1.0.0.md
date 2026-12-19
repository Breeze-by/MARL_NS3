# Waffle v3 隔离通信基线 v1.0.0

2026 年 12 月 19 日，`MR3-STAGE-V3-COMMUNICATION-v1.0.0` 固定三台机器人与一个中央控制端的 D0 通信路径。导航配置沿用 [v3.0.0](https://github.com/Breeze-by/MARL_NS3/releases/tag/MR3-NAVIGATION-STAGE-v3.0.0) 的 F1 + A2 + C0。D0 使用本机 TCP，额外等待设为 0 毫秒。仿真时钟和移动模型仍与原生程序协同，业务没有进入 ns-3 模拟无线链路。

[下载离线通信清单](https://github.com/Breeze-by/MARL_NS3/releases/download/MR3-STAGE-V3-COMMUNICATION-v1.0.0/WAFFLE_V3_COMMUNICATION.html) · [逐轮结果与适用范围](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/results/navigation-stage-v3-communication/README.md) · [建单、验证和审计](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/tools/tb_t98/README.md)

## 本次定版

- 中央使用 ROS 域 91，tb1、tb2、tb3 分别使用 93、94、95，域 92 留给网关、仿真与监督。各域使用独立的 SROS2 信任根，业务进程只挂载所需的配置、运行依赖和本端输出。没有车间直连业务路由。
- [MR3/1](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/tools/tb_t98/protocol.py) 为每车使用一条双向 TCP 连接，实验监督单独传输。每帧增加 58 字节报头。收件端核对会话、方向、流编号、序号和长度。断链触发保护，禁止直接回退。
- 绑定禁行图和动作反馈采用有界缓冲。守护沿用原有时效判据。按车核对源端、网关和转发证据，区分预热拒绝、自主阶段缺帧与收尾差异。
- 移除 SLAM 对公共 `/scan` 的额外订阅，保留各车本地雷达输入。正常停机按车域有序退出，子进程崩溃会使该轮不合格。

## 已验证的范围

带侧袋的单车宽度瓶颈图 `b1f1a2`，物理种子 1139976204。最终工单 `tbiso20d` 通过审计，中央从 G20 起在 **12.67 仿真秒达到 T95，42.67 秒达到 T98**。8 个导航请求全部闭合，6 个成功，2 个收尾取消。两路接触监测均合格，未记录到非地面接触。

自主阶段每车 427 张禁行图全部进入网关、通过守护并由端口发布。全程三车端口发往网关的 35,345 条动作反馈按序匹配。剔除监督流 89 和 95 后，全程 93,867 帧，载荷 356,149,135 B，含 MR3 报头 361,593,421 B。端口发布和导航算法实际消费分别核对。这些数字不包含无线空口开销。

[四次工程记录](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/results/navigation-stage-v3-communication/runs.csv)保留早期收尾崩溃、网关入口前缺帧及不合格轮次。仅最后一轮使用最终定版的完整修复。单图单种子不能证明普遍零丢包、性能提升或实车安全。实机部署仍需验证无线链路、跨机时钟和本地断联保护。

定版时通过 11 项主机测试和 33 项 ROS 环境离线测试，并核对了工单入口参数。测试使用隔离的本机 ROS 环境及已有记录，发布流程不启动新的机器人实验。

## 发布文件

- `WAFFLE_V3_COMMUNICATION.html` 可下载后直接打开。D0 路由和历史 A0 录包分开标注。引用的源码及原始记录链接需要相应目录。
- `runs.csv`、`robots.csv` 和 `flows.csv` 提供逐轮、逐车和逐流证据，字段说明见[结果索引](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/results/navigation-stage-v3-communication/README.md)。
- 源码包保留运行入口及必要的版本化输入。本机 ROS 根环境、构建产物、原始录包、运行密钥不随包发布。复现依赖见[本机环境](https://github.com/Breeze-by/MARL_NS3/blob/MR3-STAGE-V3-COMMUNICATION-v1.0.0/docs/LOCAL_ENVIRONMENT.md)。
