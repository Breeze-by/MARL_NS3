# EXP-07 三机器人探索配置与复现

**默认和回退均用 F0 + A0 + C0。** 折线挡墙和宽门房间沿用这套配置。若试验关注三车能否及时补齐柱廊、环廊等遮挡区域，可在启动前指定 **F0 + A2 + C0**。两套配置仅更换目标分配器，运行中不切换。每图只有一组种子与起点，保留 A2 作为研究候选，不据此更换通用默认配置。

[冻结清单](freeze.json) · [运行与核验](../../tools/exp07/README.md) · [预登记](../../NEXT_STAGE_EXPLORATION_PLAN.md) · [覆盖与接触评价协议](../../docs/EXP01_EXPERIMENT_PROTOCOL.md)

**复现结论。** 八图原始工单的 368 拍决策全部通过离线核验。两份代表工单在首批重放中均未通过工程验收，单独进行宿主流程诊断时均通过。复现了配置和覆盖达标这一结果，耗时仍有变化。[两批记录](#重放核验)分开列出。

## 八图原始配对

![开发、正式对照和留出图的 A0 与 A2 中央 T95。环廊房间 A0 截止未达，A2 用时 89.11 秒。](paired-t95.png)

T95 是从 G20 自主启动起，到中央第一次收到质量合格且覆盖达到 95% 的地图所用的仿真秒数。达标后仍运行至 G140。表内每格列出 **T95 秒 / 末次有效覆盖**，工单编号链接至逐拍审计。接触监测分别检查 ROS 车身流与 Gazebo 原生流。

| 分组 | 地图与轨迹 | A0 联合收益率 | A2 效用衰减 | 接触监测资格 |
| --- | --- | --- | --- | --- |
| 开发 | [折线挡墙](../exploration-exp05/maps-z.png) | [z0](../../local-runs/e05maps/audit/z0.json) 32.93 / 99.96% | [z2](../../local-runs/e05maps/audit/z2.json) 48.91 / 99.97% | 两轮双源合格 |
| 开发 | [宽门房间](../exploration-exp05/maps-w.png) | [w0r](../../local-runs/e05maps/audit/w0r.json) 41.80 / 99.88% | [w2](../../local-runs/e05maps/audit/w2.json) 45.49 / 99.84% | w0r 仅 ROS，w2 双源 |
| 开发 | [侧龛柱廊](../exploration-exp05/maps-p.png) | [p0](../../local-runs/e05maps/audit/p0.json) 87.78 / 99.84% | [p2](../../local-runs/e05maps/audit/p2.json) 47.84 / 99.87% | 两轮双源合格 |
| 正式 | [错位房间](../exploration-exp06/paired-maps.png) | [o0](../../local-runs/e06maps/audit/o0.json) 109.15 / 97.49% | [o2](../../local-runs/e06maps/audit/o2.json) 106.60 / 97.25% | o0 双源，o2 仅原生 |
| 正式 | [交叉走廊](../exploration-exp06/paired-maps.png) | [x0](../../local-runs/e06maps/audit/x0.json) 50.41 / 99.64% | [x2](../../local-runs/e06maps/audit/x2.json) 44.05 / 99.73% | 两轮双源合格 |
| 正式 | [环廊房间](../exploration-exp06/paired-maps.png) | [r0](../../local-runs/e06maps/audit/r0.json) 未达 / 88.46% | [r2](../../local-runs/e06maps/audit/r2.json) 89.11 / 99.90% | 两轮双源合格 |
| 留出 | [开放厅](../exploration-exp06/held-out-maps.png) | [h0r](../../local-runs/e06maps/audit/h0r.json) 52.23 / 99.82% | [h2](../../local-runs/e06maps/audit/h2.json) 47.84 / 99.90% | h0r 双源均不完整，h2 双源合格 |
| 留出 | [单车瓶颈](../exploration-exp06/held-out-maps.png) | [b0](../../local-runs/e06maps/audit/b0.json) 12.70 / 97.98% | [b2](../../local-runs/e06maps/audit/b2.json) 11.59 / 99.92% | 两轮双源合格 |

[宽门 w0](../../local-runs/e05maps/w0/result.json) 和 [开放厅 h0](../../local-runs/e06maps/h0/result.json) 启动失败，均未进入自主窗口。保留两次失败记录，表中采用各自的同种子补跑。16 个完整窗口中 13 个双源监测合格，均未记录非地面接触。其余三轮的缺口详见 [EXP-05](../exploration-exp05/maps.md#从选点到终态) 和 [EXP-06](../exploration-exp06/README.md#动作与工程资格)。[绘图数据入口](../../local-runs/e07check/plot_t95.py)

### 如何选择

- **常规对照保留 A0。** 在折线挡墙和宽门房间，A0 分别早 15.98 秒和 3.69 秒达到 T95。错位房间与交叉走廊中，A0 先达 T90、A2 先达 T95。错位房间中 A2 虽早 2.55 秒达到 T95，全窗却多走 4.48 m。[开发图里程](../exploration-exp05/maps.md) · [正式图阈值与里程](../exploration-exp06/README.md)
- **重点检查后段漏区时试用 A2。** 侧龛柱廊中 A2 提前 39.94 秒达到 T95。环廊房间中，A0 的第三台车两次因进展不足取消目标。中央图和本地图并集共有 4,674 个未知可达格，A2 最终将这些格子全部正确标为自由。两轮轨迹和目标执行均有差异，无法只凭此配对确定停滞的唯一原因。[逐格核对](../exploration-exp06/README.md#环廊房间东侧的覆盖差异)
- **通行任务单独验收。** 瓶颈图从两侧分散起步，两轮均在首车入通道前达到 T95。b2 的车心进入避让位，车身仍有部分留在通道。两轮都没有车贯通，不能据此认定主动让行有效。[两侧起点、避让位与实测占用](../exploration-exp06/README.md#留出图)

## 冻结范围与回退

| 组件 | 固定条件和入口 |
| --- | --- |
| 三车闭环 | [原导航底座](../../docs/releases/navigation-stage-v2.0.0.md)与 ROS 直连传输。两臂都用原 SLAM、地图融合、Nav2、目标生命周期和保护链。只在事后用世界投影与独立轨迹评价。 |
| F0 与 C0 | [F0](../../docs/EXP01_L5_AUDIT.md) 使用 `rl04_approach_v2`，每车最多 5 个候选。[联合掩码](../../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py)与[路线准入](../../net01/room_coordination/route_admission.py)保持原状。在途任务保持，等待和新派发受共同约束。 |
| A0 | [原分配器](../../net01/room_coordination/plain_selector.py)穷举合法联合分配，按前沿收益、近邻重叠与时间代价选点。重叠半径 2 m，估时参考速度 0.26 m/s，分配周期 5 仿真秒。 |
| A2 | [实跑源码](../../local-runs/e06maps/r2-src/tools/exp05/assignment.py)按效用减去路径代价贪心分配，距离权重 0.2/m。对已承诺和同拍已选目标，按 10 m 半径降低视线内候选效用，占据格遮挡。原始意向仍要通过共同准入。 |

回退时，先让当前工单按原停机流程退出，保留日志。下一轮使用新目录和新会话，保持同图、同起点与同种子，按[运行说明](../../tools/exp07/README.md)选择 A0 工单。[实跑中央入口](../../local-runs/e05maps/z0-src/tools/exp05/maps_hq.py)在分配前读取工单。八图均未启用紧凑 Rooms 的 H1.1 门洞租约。这里的 A0 指目标分配器，ROS 直连传输在两臂中保持一致。

## 起步和专项结果的适用范围

| 问题 | 已验证行为与限制 |
| --- | --- |
| 集中起步 | [早期 f07、r01](../../docs/EXP01_EVIDENCE_MAPS.md)记录了首目标取消与起点受阻。[紧凑 Rooms 的 s04r07](../../local-runs/e02/ready/s04r07.json)三车各自首次成功后，在 G36.12 启用共享导航，中央 T95 为 110.34 秒。[轨迹与首任务](../exploration-exp02/README.md#8-原紧凑房间的探索复现)仅支持这一条件。 |
| 交叉口与窄道 | [EXP-02 固定任务](../exploration-exp02/closeout-pairs/report.md)中，同发与错时通行结果不同，目标成功时仍可能占道。[C1/C2 预约与实际交接](../exploration-exp03/README.md)在已知资源上验证，未证明通用探索能自动解除自然等待环。 |
| 紧凑门洞 | [r07、r08](../exploration-exp03/follow-path.md#rooms-断续停车修复)用[专用租约](../../local-runs/e03fix/transit.json)和[车端执行器](../../local-runs/e03fix/r07-src/exploration_relay.py)，各核实一次原动作穿越、终态和整车清空释放。两轮同种子的 T95 为 87.75 和 79.24 秒。[r08 原生监测](../../local-runs/e03fix/analysis-r08/summary.json)未覆盖全窗。 |
| 其他前沿和分配器 | [F1](../../local-runs/e04pilot/ready/f1a.json)保留为实验对照。F2 首轮无合格中央样本，[复测](../exploration-exp04/README.md#f2-最后复测)末覆盖 87.75%，按用户决定搁置。[A1 紧凑 Rooms](../exploration-exp05/README.md#rooms-闭环先导)主要由一车承担里程，[A3 柱廊 p3](../exploration-exp05/maps.md#p3-的东侧覆盖缺口)末覆盖 93.83%，两者均未纳入本次冻结组合。 |

## 重放核验

**历史窗口离线核验通过。** [核验程序](../../tools/exp07/verify.py)对照工单、实跑源码绑定与归档结果，从各拍实收的 F0 候选复算三车选择，核对 701 维编码、联合掩码和动作 UUID。A0、A2 各 184 拍，8 对共 368 拍均通过。三视图的覆盖指标由原始 CSV 重算。这里只重算已记录输入上的决策和指标，未重新运行传感器、SLAM 或 F0。

**首批闭环重放通过 0/2。** [输入比对](../../local-runs/e07rep/replay-inputs.json)保留了原工单与新会话的对应关系。两轮使用各自原种子、起点、地图、覆盖分母与策略参数，分别要求完整 120 仿真秒、23 拍可核验记录和退出证明。达标时刻与实测轨迹允许有差异。本次重放不加入原八图配对，也不作独立重复。

| 代表工单 | 会话 | 工程验收 | 中央 T95 与末覆盖 | 接触与停机 |
| --- | --- | --- | --- | --- |
| [折线挡墙 A0](../../local-runs/e07rep/ready/z0.json) | 2026124201 | [自主 7.88 秒后中断](../../local-runs/e07rep/z0/result.json) | 缺值 | 无完整接触证据，未确认运动停止 |
| [环廊房间 A2](../../local-runs/e07rep/ready/r2.json) | 2026124202 | [运行满 120 秒](../../local-runs/e07rep/r2/result.json)，退出资格未通过 | 缺值 | 接触未审计，主程序记录已停止 |

z0 在 G20 已进入自主窗口，至 G27.88 守护程序报告 `time_control_state_wall_timeout`，停止观察服务 `/net01/time_control/stop_observe` 也超时。[执行记录](../../local-runs/e07rep/execution.jsonl)中该工单止于 `HOST_STARTED`，缺少正式退出证明。两轮均保留原始数据，不分析录包。历史 z0 的 32.93 秒、r2 的 89.11 秒只属于此前的配对。

r2 的主程序和两路观察器退出码均为 0，原工程流程标记为 `UNQUALIFIED_PRESERVED`。[归档扫描](../../local-runs/e07rep/r2.cli-daemon-cleanup/result.json)没有匹配到该轮的 ROS CLI 守护进程，目标进程退出字段为空。按[已有辅助规则](../../local-runs/e07rep/r2.optional-cli-audit.json)只替换该项判据后通过复核。这个结果无法证明扫描前的进程状态，原工程资格仍未通过。

**另行登记的宿主流程诊断通过 2/2。** 确认首批 z0 宿主退出并精确核实归属后，项目清理程序[关闭了一个旧会话的 CLI 守护进程](../../local-runs/e07iso/previous-z0-cli/result.json)。[诊断工单](../../local-runs/e07iso/replay-inputs.json)沿用原运行源、参数和严格验证器，每轮用独立进程串行启动，运行中不并发 ROS 检查或离线回放。两轮均[取得退出证明](../../local-runs/e07iso/execution.jsonl)，分别完成 120 仿真秒和 23 拍核验。ROS 与原生接触监测均合格，未见非地面接触。保留首批结论，不能据此判定首批失败原因。

| 工单与会话 | 中央 T90 / T95 秒 | 末次有效覆盖 | 中央 AUC | 最小车间底盘净空 | 目标成功 / 取消 / 截止未结 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [折线挡墙 A0](../../local-runs/e07iso/audit/z0.json) · [2026124211](../../local-runs/e07iso/z0.verify.log) | 32.97 / 39.22 | 99.90% | 0.8857 | 0.421 m | 8 / 4 / 2 |
| [环廊房间 A2](../../local-runs/e07iso/audit/r2.json) · [2026124212](../../local-runs/e07iso/r2.verify.log) | 85.32 / 94.06 | 95.87% | 缺 | 0.274 m | 15 / 1 / 3 |

与各自原工单相比，折线挡墙 A0 晚 6.29 秒达到 T95，环廊房间 A2 晚 4.95 秒。后者的[中央起始样本](../../local-runs/e07iso/post-exit/r2/T95/central_merged.csv)未通过占据配准质量检查，因此 AUC 留空。两轮属于不同地图，不比较两者的绝对用时。

此次冻结仅覆盖三车 Gazebo 探索，未验证无线传输、实机安全或跨种子稳定性。
