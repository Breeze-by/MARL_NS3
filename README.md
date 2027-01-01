# MARL_NS3 三机器人协同探索与无线通信研究

[ROSORIN 麦轮探索与实车部署准备](rosorin_sim_ws/README.md) · [仿真定版 v1.0.0](rosorin_sim_ws/releases/rosorin-sim-v1.0.0/README.md) · [首车只读检查](rosorin_sim_ws/deployment/README.md)

**[项目本地定版 v3.2.0](docs/releases/project-v3.2.0.md)**　[三图决策周期实验](results/tb-rate/README.md) · [v3.1.0 阶段报告](EXPLORATION_COMMUNICATION_REPORT.md) · [压缩与减发结果](results/tb-light/README.md) · [逐拍查看三车分工](results/tb-allocation/compare.html)

**新单 AP 工单每 1 仿真秒进行一次全队决策，新目标有效期也为 1 仿真秒。** 从 G21 到 G139 最多 119 拍。用 [`tools.tb_light`](tools/tb_light/README.md) 建单，明确选择 `--arm good`（常规 Wi-Fi）或 `--arm load:240`（同频竞争）。默认使用 `light`，完整上行对照显式指定 `--profile compact`。两种工况与两种配置都采用上述周期。

[40 轮决策周期实验](results/tb-rate/README.md)使用常规 Wi-Fi、`light` 和 0.25 倍仿真速度。1 秒组有 **5/9 轮合格且守时**。该设置尚未在所有地图、同频竞争、`compact` 或实车上验证。历史 5 秒工单按[原版本](docs/releases/project-v3.1.0.md)及各自的源码绑定复现，双 AP、D0 和实车配置不变。

**[Waffle v3 安全修订 v2.3.0](docs/releases/stage-v3-safe-v2.3.0.md) 已定版。** 沿用[导航底座 v3.0.0](docs/releases/navigation-stage-v3.0.0.md) 的 F1 + A2 + C0。 三台 TurtleBot3 Waffle 在 Gazebo 中用雷达建图，各自通过 Nav2 规划和避障。中央用双波前检测寻找可达前沿，依次分配目标时折减重复探索的效用，继续检查邻机路线和在途任务。C1、C2 预约研究暂停。

复现 D0 导航基线用[自动归档入口 `tools.tb_t98`](tools/tb_t98/README.md#存储与恢复)，该入口默认 5 秒，可在建单时显式选择 `--period-s 2`。没有已接纳的有效目标时，车端保持停车。从 G20 起，只记录中央首次收到的质量合格地图达到 95% 和 98% 正确覆盖所用的仿真秒数。T95 只记时，T98 触发正常停机，未达时最迟在 G140 结束自主探索。安全保护始终优先。

**[隔离通信基线 v1.0.0](docs/releases/stage-v3-communication-v1.0.0.md)** 为三台机器人和一个中央控制端分别设置通信域。该版将跨端业务按 MR3/1 封装，经 D0 本地 TCP 网关传输。原导航发布版 A0 直连数据与旧版四路对照各自保留。

[定版隔离网关通信清单（HTML）](docs/WAFFLE_V3_COMMUNICATION.html) · [四次工程记录与逐流统计](results/navigation-stage-v3-communication/README.md) · [查看 GitHub Release](https://github.com/Breeze-by/MARL_NS3/releases/tag/MR3-STAGE-V3-COMMUNICATION-v1.0.0)

## 从这里开始

| 想了解什么 | 入口 |
| --- | --- |
| 1 秒周期在哪些地图上能按时决策 | [v3.2.0 定版说明](docs/releases/project-v3.2.0.md) · [三图十档实测矩阵](results/tb-rate/rate.png) · [40 轮逐单记录](results/tb-rate/summary.csv) |
| 复现上一版单 AP 仿真 | [项目 v3.1.0](docs/releases/project-v3.1.0.md) · [v3.1.0 GitHub Release](https://github.com/Breeze-by/MARL_NS3/releases/tag/MR3-PROJECT-v3.1.0) · [Light v1.0.0](docs/releases/stage-v3-light-v1.0.0.md) |
| 本阶段做了哪些探索和无线通信实验，为什么考虑更换任务 | **[无线通信如何影响三机器人协同探索？阶段研究报告](EXPLORATION_COMMUNICATION_REPORT.md)** · [逐拍查看三车派单](results/tb-allocation/compare.html) |
| 2026 年 12 月 25 日，拥塞、断链和跨接入点切换时车怎么走 | [三图九种子的 56 次运行](results/tb-wifi-motion/README.md) · [双 AP 仿真与复核](tools/tb_roam/README.md) |
| 2026 年 12 月 24 日，信息过期后如何继续探索 | [中央旧图派单与车端断链验收](results/tb-hold/README.md) · [仿真入口](tools/tb_hold/README.md) |
| 2026 年 12 月 23 日，无线网关改动和验证 | [入网、分车放行和预热](results/tb-wifi/README.md#7-12-月-23-日复核与修订) · [平衡排程与删失分析](tools/tb_wifi/README.md#新对照的顺序与删失分析) |
| 2026 年 12 月 22 日，Waffle v3 的导航消息如何经过 ns-3.40 Wi-Fi | [三种无线条件与 D0 对照](results/tb-wifi/README.md) · [跟踪一条导航目标](results/tb-wifi/packet.html) · [抓包与重放](results/tb-wifi/proof/README.md) · [研究入口与复核](tools/tb_wifi/README.md) |
| 一次读完从 EXP-01 到十图确认的导航研究 | **[TurtleBot3 Waffle 协同探索与导航底座研究总报告](NAVIGATION_BASE_REPORT.md)** |
| 了解系统分工和既往通信研究 | [图文项目指南](docs/PROJECT_GUIDE.md) |
| 查看 v3 的选型依据 | [三套配置十图确认](results/tb-final/README.md) · [共同区组汇总](results/tb-final/summary.csv) · [运行与复核](tools/tb_final/README.md) |
| 比较 Waffle 的八种探索配置 | [四图三种子对照](results/tb-compare/README.md) · [折线挡墙未达复盘](results/tb-compare/zigzag.md) · [复现与审计](tools/tb_compare/README.md) |
| 比较 C1、C2 和无预约通行 | [十字路口与侧袋窄道专项](results/tb-passage/README.md) · [复现入口](results/tb-passage/protocol.md#复现入口) |
| 复查已暂停的通行预约研究 | [EXP-08 探索先导与固定通行记录](results/exploration-exp08/README.md) · [预登记方案与验收步骤](docs/EXP08_COORDINATION_STUDY.md) |
| 回顾 EXP-01 至 EXP-07 的结果与失败 | [三机器人协同探索与路径协调研究报告](EXPLORATION_EXP01_TO_07.md) |
| 查阅历史探索与路径协调阶段计划 | [下一阶段执行计划](NEXT_STAGE_EXPLORATION_PLAN.md) |
| 查当前版本、证据边界与历史待办 | [当前状态](docs/CURRENT_STATUS.md) · [研究路线](PROJECT.md) |
| 看阶段导航 v2 的四路通信发布和运行交接 | [通信发布说明](docs/releases/stage-v2-communication-v1.0.0.md) |
| 看逐批结果、图表和原始记录位置 | [结果索引](results/README.md) |
| 检查本机环境或复现旧版演示 | [环境与复现](docs/SETUP.md) · [本机运行目录](docs/LOCAL_ENVIRONMENT.md) · [演示命令](docs/DEMO.md) |
| 找历史报告或恢复备份 | [历史归档与备份](archive/README.md) |

## 当前基线和结果

[四图三种子节拍对照与修复验证](results/tb-cadence/README.md)中，原批次 7 对可直接比较，两个周期各 6 对达到 T98。最终修订的两轮验收均通过工程审计，其中错位房间在 120 仿真秒内未达到 T98。[45 轮记录](results/tb-cadence/attempts.csv)按版本区分原对照、异常与复测。

[十图对照](results/tb-final/README.md)在相同地图、起点和物理种子下比较三套配置。三方均可评价的 32 组中，F1 + A2 + C0 有 30 组达到中央 T95。F1 + A1 + C0 为 27 组，F0 + A0 + C0 为 26 组。这批试验使用固定窗口，不能据此推算新入口的 T98 命中率。[逐组数据](results/tb-final/pairs.csv) · [启动失败与适用范围](docs/releases/navigation-stage-v3.0.0.md)

[EXP-08](results/exploration-exp08/README.md)保留通行预约、工程失败及监测缺口的原始判定。历史试验按各自工单和时长复核，F0 + A0 + C0 仅用于历史对照与回退。本次定版仅涉及仿真研究，不包含新增训练或实车试验。

## 目录

| 路径 | 用途 |
| --- | --- |
| `docs/` | 指南、运行说明、设计与正式发布说明 |
| `results/` | 当前结果索引、轻量汇总和逐轮小表 |
| `local-runs/` | 少量随源码发布的运行依赖，以及仅在本机保留的原始实验记录和运行输出 |
| `workspace/`、`policy/`、`config/`、`inputs/`、`assets/` | 冻结机器人、模型、配置、回放输入与仿真资产 |
| `net01/`、`net01d/`、`net01e/`、`tools/` | 运行适配、原生链路、评价和本机演示 |
| `archive/`、`provenance/` | 历史入口、版本来源、备份与恢复说明 |

现用入口依赖已绑定的工程绝对路径和运行产物，详见[本机清单](docs/LOCAL_ENVIRONMENT.md)。各子包许可证见 [NOTICE](NOTICE.md) 和 [LICENSE](LICENSE)。

## 无仿真启动检查

从项目根目录查看单 AP 通信研究的参数，不建单、不启动 Gazebo。

```bash
/usr/bin/python3 -B -m tools.tb_light --help
```

[单 AP 运行与复核](tools/tb_light/README.md)列出建单和审计步骤。[D0 基线](tools/tb_t98/README.md)、旧版 [V4 演示](docs/DEMO.md)与 [PPO 记录重放](docs/SETUP.md#cpu-记录重放)各有独立入口。
