# MARL_NS3 三机器人协同探索与无线通信研究

三台模拟机器人各自用雷达建图、规划路线和避障。中央负责分配探索目标，既往通信实验使用固定 PPO 策略，阶段导航底座 v2 使用确定性选点。关键消息可以走 ROS 直连、本地代理或 ns-3 模拟 Wi-Fi，便于研究通信怎样改变探索表现。

## 从这里开始

| 想了解什么 | 入口 |
| --- | --- |
| 从零了解项目、已有结果和下一步 | [图文项目指南](docs/PROJECT_GUIDE.md) |
| 查当前版本、证据边界、待办 | [当前状态](docs/CURRENT_STATUS.md) · [研究路线](PROJECT.md) |
| 看逐批结果、图表和原始记录位置 | [结果索引](results/README.md) |
| 检查本机环境或进行演示 | [环境与复现](docs/SETUP.md) · [本机运行目录](docs/LOCAL_ENVIRONMENT.md) · [演示命令](docs/DEMO.md) |
| 找历史报告或恢复备份 | [历史归档与备份](archive/README.md) |

## 当前基线和结果

- **已批准的阶段导航底座 v2**采用 `base26-v2` 和确定性选点 `room-observed-gain-rate-v1`。首选 `Rooms6101-Wide-v1`，次选 `Zigzag-Baffle-Wide-v1`，侧龛柱廊用于补充。仅 ROS 直连 A0 通过本版验收，三图各四个独立种子，12/12 达到中央 T95，最慢 90.51 仿真秒。四路接线未纳入本版发布。PPO v1.1.0 保留为备选研究对照，运行时不切换到 PPO。发布标签为 `MR3-NAVIGATION-STAGE-v2.0.0`。[发布说明](docs/releases/navigation-stage-v2.0.0.md) · [导航定版测试报告](results/navigation-stage-v2/navigation-freeze-test-report.md)
- **最新房间与侧龛柱廊四路复验**每图 8 个独立种子，64 轮全部合格，52 轮达中央 T95。房间 Wi-Fi B 达标 7/8、无额外延时代理 D0 达标 4/8。两张图各有 4 对 B 更快、4 对更慢，未复现稳定退化。柱廊在同一代理增加单向 500 真实毫秒时，8 对中 7 对更慢。[数据与消息追踪](results/rooms-pillar-communication/README.md)
- **既有 NS-3 集成发布 v2.0.0**固定 ROS 直连 A0 导航 V4。三图两种子共有 6 个合格窗口，5 个达到中央 T95，OpenRing 有 1 个完整窗口未达。另保留 1 次启动失败。[发布与证据](docs/releases/ns3-integration-v2.0.0.md)
- **较早的房间与走廊四路 V4**有 16 个合格窗口和 13 次达标。房间两轮 B 未达标，这一发现促成上述独立复验。见[原批次结果](results/ns3-v4-four-transport/README.md)。
- **本机困难地图诊断**在 ROS 直连下独立开展。隔断走廊的试验前后都未达标，立柱凹区单对复验更快但规划失败更多。见[导航诊断](results/navigation-diagnostics/README.md)。

T95 是自主探索开始后首次观察到质量有效、覆盖达到 95% 的仿真用时。启动失败、缺测、预算内未达和达标分别记录。

## 目录

| 路径 | 用途 |
| --- | --- |
| `docs/` | 指南、运行说明、设计与正式发布说明 |
| `results/` | 当前结果索引、轻量汇总和逐轮小表 |
| `local-runs/` | 本机实验原始记录、配置绑定和运行输出 |
| `workspace/`、`policy/`、`config/`、`inputs/`、`assets/` | 冻结机器人、模型、配置、回放输入与仿真资产 |
| `net01/`、`net01d/`、`net01e/`、`tools/` | 运行适配、原生链路、评价和本机演示 |
| `archive/`、`provenance/` | 历史入口、版本来源、备份与恢复说明 |

现用入口依赖已绑定的工程绝对路径和运行产物，详见[本机清单](docs/LOCAL_ENVIRONMENT.md)。各子包许可证见 [NOTICE](NOTICE.md) 和 [LICENSE](LICENSE)。

## 无仿真启动检查

以下命令在已有的本机 V4 工作区运行。演示检查使用原 q418 模板、运行依赖和[已备份的演示脚本](https://github.com/Breeze-by/MARL_NS3/blob/3c3f46bf108ffbccce78deb4b332f48f66a241b3/tools/demo.sh)。

```bash
bash tools/demo.sh --check --mode b --map rooms
python3 tools/replay_cpu.py --output outputs/current-cpu-replay.json
```

第一条检查本机模板、源码和资源。第二条复核三份固定策略观察，输出路径须使用新文件名。正式运行请按[环境与复现说明](docs/SETUP.md)新建配置和记录。
