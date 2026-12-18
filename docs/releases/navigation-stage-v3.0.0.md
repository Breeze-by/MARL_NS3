# Waffle 导航底座 v3.0.0 · F1 + A2 + C0

2026 年 12 月 19 日，标签 `MR3-NAVIGATION-STAGE-v3.0.0` 固定三台 TurtleBot3 Waffle 在 ROS 直连下的探索配置，供后续通信实验使用。C1、C2 预约研究暂停。v3 尚无四路通信对照。

## 本版固定的行为

| 组件 | 运行行为 |
| --- | --- |
| F1 | 从每台机器人实际可达的区域开始，用双波前检测寻找探索前沿。 |
| A2 | 依次分配目标，折减其他机器人预计可覆盖区域的效用，减少重复探索。 |
| C0 | 保留目标间距、邻机在途路线检查与任务保持。中央分配高层目标，机器人端由 Nav2 规划和避障。 |
| 评价与停机 | 从 G20 起按中央实际收到的质量合格融合地图计时。首次达到 95% 记录 T95，首次达到 98% 记录 T98 并请求正常停机。最迟在 G140 结束自主探索，安全保护始终优先。 |

[定版入口](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/tools/tb_t98/baseline.py)限定工单后缀 `f1a2`。网络条件 `A0` 表示 ROS 直连，与目标分配器 `A2` 分开记录。每 5 个仿真秒分配一次，参考真值仅供独立评价，不参与选点。

本版沿用[环廊先导验证的停派核查](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/results/exploration-exp08/pilot.md#收尾与缺测)。T98 提前结束时，如下一拍仍在等分配回执，须在超时前证实同会话、同进程的控制器已停止派发，才解除这一等待。仍须核实受控时钟、实际停稳、请求闭合、归档和双源接触记录。监测缺口不能记作无接触。

## 选型依据与限制

[十图确认](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/results/tb-final/README.md)比较了同图、同起点、同物理种子的三套配置。36 个计划区组中，32 组三套都可评价。原试验按固定 120 仿真秒观察，完整未达按 120 秒计入限制用时，缺测不填时间。

| 配置 | 共同 32 组达到中央 T95 | 平均限制用时（仿真秒） | 三套双源监测均完整的 28 组达到 T95 |
| --- | ---: | ---: | ---: |
| F0 + A0 + C0 | 26 | 68.44 | 23 |
| F1 + A1 + C0 | 27 | 64.14 | 23 |
| **F1 + A2 + C0** | **30** | **59.77** | **26** |

[逐次记录](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/results/tb-final/attempts.csv)保留 16 次自主前启动失败和 4 个最终缺测位置。错位房间中 F1 + A2 + C0 仅 1 个可评价窗口达标，另 2 个未达。首区组跨越宿主负载调整，宿主曾发生权限失陷，可信度尚未恢复。这批历史结果仅支持本机仿真选型，不能推算新入口的 T98 命中率，也不构成实机安全认证。

## 定版检查与复现

定版入口 3 项离线测试通过，原有阈值、审计、停机与分配等待检查 21 项通过。在干净的待发布源码目录中，`--help` 可用，十图静态资格核验通过。使用本机挂载环境，成功编译原生接触观察器并创建 `b1f1a2` 工单。此次定版未启动新仿真。

- 从项目根目录运行 `python3 -B -m tools.tb_t98.baseline --help` 查看参数。按[操作指南](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/tools/tb_t98/README.md)完成环境核对和独立建单。发布不会自动启动实验。
- 联合仿真依赖[本机运行环境](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/docs/LOCAL_ENVIRONMENT.md)中的 ROS 2 Humble、Gazebo Classic、机器人构建与安装目录、原生网络程序及共享库、步进插件和时钟观测程序。源码包在 `local-runs/` 原相对路径保留必要源码、静态输入和校准依据，未包含完整运行环境或原始仿真记录。迁移主机需重新构建并核对路径绑定。
- 后续通信比较应固定导航、地图、起点、物理种子和安全设置，核对融合导航地图与在途路线经指定链路实际送达并被使用。复现[阶段 v2 四路通信](https://github.com/Breeze-by/MARL_NS3/blob/MR3-NAVIGATION-STAGE-v3.0.0/docs/releases/stage-v2-communication-v1.0.0.md)时沿用原版本和评价规则，结果与 v3 分开。
