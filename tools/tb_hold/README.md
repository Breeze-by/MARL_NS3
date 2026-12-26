# 通信信息过期后继续探索

`tools.tb_hold` 是隔离的 Gazebo 仿真实验入口。研究问题是，当信息变旧、更新迟到或缺失时，机器人用最后实收的观测继续运行，目标选择、行驶路线与探索完成情况会怎样变化。工单标识为 `waffle-last-received-v1`。原有 `tools.tb_wifi` 和 `tools.tb_stable` 保留硬性时效保护，供同条件对照。此模式只用于仿真。

## 处理原则

| 情况 | 研究模式的行为 | 可核查记录 |
| --- | --- | --- |
| 中央已收到地图、位姿、路线，数据超过年龄门限 | 保留原时间戳，允许进入候选选择和路线检查 | `controller/allocation-events.jsonl` 中的 `stale_hq_maps`、`traditional_real_decision`、`active_route_guard_snapshot` |
| 车端已有禁行掩码，失去后续更新 | Nav2 继续用实收数据，超龄本身不撤销正在执行的目标 | `robot-ports.json` 的 `motion.events`、`mask_age` |
| 中央依据旧里程计和旧定位修正生成邻车掩码 | 记录真实的输入时间和超龄原因，新生成时间与源观测年龄分别查看 | `peer-keepout.jsonl` 中的 `held_sources`、`ages` |
| 跨端健康或就绪消息停止更新 | 记录超过原限值的情况，收到明确的不可用消息仍按实处理 | `comm-audit/<ID>.json`、`audit/<ID>.json` 的网关连续性记录 |
| 从未收到、来源错误、时间异常、目标已取消、路线不属于当前目标 | 原有有效性、几何、目标归属与生命周期约束仍执行 | 原始守卫和 Action 日志 |

新目标仍需车端真实接纳。过期的命令不能借此重放，失去目标的车辆不会自行前进。原有导航避障、接触监测、时钟与进程保护、停机、动作闭合和网络审计保留。无可用路线、缺少源时刻 TF 或传输进程退出仍可能阻止探索。旧信息可以继续使用，不保证任何时候都能分配目标。

## 实验与比较

同一组比较固定地图、起点、物理种子、F1+A2+C0、5 秒节拍、Nav2 和其余保护。在同一种观测策略内比较不同通信条件，再在相同通信条件下比较两种观测策略。只改变一种因素。G20 开始，T95 记时、首次有效 T98 停机、未达最迟 G140 停机。分别报告正常未达、真实保护、数据缺失和工程异常。过期事件与实际暂缓派单分开统计。

按共享主机规则检查资源，使用未占用的工单名和会话号。从项目物理根目录运行，`plan` 只建单，`run` 启动仿真。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -B -m tools.tb_hold --task "${TASK:?}" --arm "${ARM:?}" plan \
  --case x3f1a2 1046384817 "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_hold --task "$TASK" --arm "$ARM" run
```

- [无线条件](../tb_wifi/README.md)使用 `good`、`poor`、`weak` 或已登记的 `attenuation:23` 等，采用原生 ns-3 TCP/Wi-Fi。
- [手动干预](../tb_comm/README.md)使用 `d0` 至 `d5`、`j1`、`j2`、`l1`、`l2`。例如 `l2` 是 0.30 仿真秒单程等待，上报的地图和路线按 30% 概率在交付应用前被丢弃。

复核时按 `decision_id` 对齐超龄标记、决策快照、实际下发和车端接纳。某个旧缓存存在，不足以说明它改变了目标。车端检查同一 UUID 的接纳、超龄、速度转发、掩码更新及最终结果。时钟停滞、失联导致的传输故障和任务完成分别解释。不能将本模式部署到实车。

## 单独延迟 Wi-Fi 上行地图

在 `plan`、`run` 和 `archive` 的子命令前都使用 `--arm good --map-delay-s 5`，同组对照使用 `--arm good --map-delay-s 0`。两组沿用同一原生 ns-3 TCP/Wi-Fi 配置，均不注入丢帧。该参数控制完整收件到中央应用发布之间的额外等待，单位是仿真秒。无线传输本身仍有耗时。

R92 从 G20 起捕获的三车本地 SLAM 地图（流 21、41、61）经原连接按序收齐后，按地图流独立等待。G20 前捕获的帧按原规则放行。目标、位姿、路线和其他业务不用等待地图的附加计时结束。保留原地图时间戳。网关关闭时仿真钟可能已冻结，此时只在探索结束后的 `closing_drain` 阶段允许提前排空剩余帧，不计入窗内收件。

`plan.json` 和 `ready/<ID>.json` 中的 `map_delay_ns` 固定本轮设置。`ros-delay-queue.json` 的 `map_ready_sim_ns`、`map_due_sim_ns` 和 `release_sim_ns` 分别记录可按序放行、计划放行及实际放行时刻。`comm-audit/<ID>.json` 的 `evidence.map_delay` 给出窗内附加等待和从网关捕获到放行的分布，另列跨窗及停机后提前排空的数量。判断派单时地图有多旧，仍要核对中央决策的原始时间戳。

## 可恢复的短时断链

`burst` 档在原生信道的 G25.50 到 G26.30，给每车与接入点的双向链路额外施加 160 dB 损耗，再恢复原传播配置。网关继续交给真实模拟 TCP 传输，不手工迟发或重造下一帧。仅在缺少此独立构建且本机项目依赖齐备时执行 `/usr/bin/python3 -B -m tools.tb_hold.burst`，产物位于 `local-runs/tbhold24dev/native`。已存在的构建和历史无线构建均保留。

```mermaid
flowchart LR
  A[接收有来源时间的业务观测] --> B{可用于当前任务吗}
  B -->|从未收到或无效| C[继续等待或执行原有保护]
  B -->|有效| D{超过原年龄门限吗}
  D -->|是| E[记录超龄与原时间戳]
  E --> F[用实收缓存决策或执行]
  D -->|否| F
  F --> G[新消息到达后更新缓存]
```

已通过完整审计的工单可运行 `/usr/bin/python3 -B -m tools.tb_hold.report 工单名`。输出中 `held_map_slots` 是有旧图的决策，`blocked_slots` 是仍因缺输入、路线或取消状态受阻的决策。`nonzero_commands` 只统计车端实际转发的超龄非零指令，未启用该记录的旧工单返回空值。输出指令与真实位移分别核实。未闭合的失败工单保留故障证据，不进入此汇总。
