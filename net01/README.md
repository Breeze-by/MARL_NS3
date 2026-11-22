# 网络适配与时间控制

这一层连接机器人业务、中央调度与 ns-3。ROS 直连走 A0，本地代理对照用 D0 和 D500，B 通过 TCP 和 ns-3 模拟 Wi-Fi 发送实际业务。当前本机 V4 四路对照完成 16 个合格窗口，其中 13 个达中央 T95。[四路逐轮结果](../results/ns3-v4-four-transport/README.md)

| 想找什么 | 实现入口 |
| --- | --- |
| 联合仿真的本机入口 | [运行工单](run_network_case.py) · [生产启动](../net01e/followup01/production_host.py) |
| 地图、机器人状态、已有导航路径 | [Topic 传输](topic_wire.py) · [共享导航地图](shared_navigation_map.py) |
| 目标下发、接收、取消与结果 | [Action 传输](action_wire.py) |
| 仿真推进和计时 | [时间控制](time_control_runtime.py) |
| 当前可用的配置与运行环境 | [环境清单](../docs/LOCAL_ENVIRONMENT.md) · [本机演示](../docs/DEMO.md) |

当前研究任务见[通信因果方案](../docs/COMMUNICATION_CAUSAL_REVIEW.md)。2026-11-10 的早期 UDP、可靠 Action 与启动诊断记录见 [v2.0.0 保留的阶段记录](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NS3-INTEGRATION-v2.0.0/net01/README.md)。
