# EXP-08 双环办公室与环廊房间探索先导

**正式 72 轮仍未放行。** 环廊 A2+C2 核实一次双车严格交接，C1 仍缺独立足迹对登记方向的验证。原版 3 次、许可修订版双环办公室 6 次、环廊含启动后继 7 次，共 16 次尝试。修订后两图 12 个位置有 11 个工程合格窗口，其中 10 个双源监测合格。双环办公室收尾失败和环廊首轮启动失败分别保留。每图仅一个种子，结果不能用于算法排名。

## 双环办公室

双环办公室两种预约均未通过严格交接。原版完成 3 轮，修订许可时间戳后另起一批 6 轮，后者 5 轮工程合格，1 轮收尾失败。两个批次均固定 F1，同图同种子。修订仅将[许可时间转换](../../tools/exp08/coordinator_clock.patch)统一到 ROS 纳秒，未改变租期或清空判据。按[预登记方案](../../docs/EXP08_COORDINATION_STUDY.md#42-固定通行和探索先导)，先导不并入正式统计。

### 逐轮记录

自 G20 起计仿真秒。“未达”表示 120 秒预算内未达到该阈值。每行链接到原始审计或失败证明。[原版进度](../../local-runs/tb8pil18/progress.jsonl) · [修订版进度](../../local-runs/tb8pns18/progress.jsonl) · [执行日志](../../local-runs/tb8pns18/execution.jsonl)

| 批次 | 组别 | T95 | T98 | 许可不可用次数 | 停车估计（车秒） | 预约结果 |
|---|---|---:|---:|---:|---:|---|
| 原版 | [A1+C0](../../local-runs/tb8pil18/audit/d1f1a1c0.json) | 未达 | 未达 | — | — | 无预约机制 |
| 原版 | [A1+C1](../../local-runs/tb8pil18/audit/d1f1a1c1.json) | 未达 | 未达 | 2750 | 100.85 | 未触发 |
| 原版 | [A2+C2](../../local-runs/tb8pil18/audit/d1f1a2c2.json) | 未达 | 未达 | 2857 | 139.49 | 前车未穿越，后车等 20.9 秒撤回 |
| 修订 | [A1+C0](../../local-runs/tb8pns18/audit/d1f1a1c0.json) | 未达 | 未达 | — | — | 无预约机制 |
| 修订 | [A1+C1](../../local-runs/tb8pns18/audit/d1f1a1c1.json) | 未达 | 未达 | 44 | 213.91 | tb3 等 35 秒撤回 |
| 修订 | [A2+C2](../../local-runs/tb8pns18/audit/d1f1a2c2.json) | 未达 | 未达 | 81 | 98.60 | tb2 等 14.8 秒获准，方向未核实 |
| 修订 | [A1+C2](../../local-runs/tb8pns18/audit/d1f1a1c2.json) | 74.19 | 78.61 | 45 | 51.01 | 未触发，自主 78.62 秒 |
| 修订 | [A2+C1](../../local-runs/tb8pns18/audit/d1f1a2c1.json) | 未达 | 未达 | 67 | 86.30 | 未触发 |
| 修订 | [A2+C0](../../local-runs/tb8pns18/post-exit/d1f1a2c0/proof.json) | 工程失败 | 工程失败 | — | — | 受控时钟超时 |

### 停车、排队和占道

许可不可用只数自主窗口内[中继日志](../../local-runs/tb8pns18/d1f1a1c1/exp08-relay.jsonl)中原因是 `permit_unavailable` 的 `drive` 事件。事件数受命令变化频率影响。停车为补充诊断，用[驱动记录](../../local-runs/tb8pns18/d1f1a1c1/drive_diagnostics.csv)中同一车辆相邻 `driver_sim` 采样间隔与自主窗口的交集，在前一采样左右轮实测速度绝对值都小于 0.01 m/s 时累计，三车相加。包含无目标、恢复、保护等停车，仅统计有中继的组别。窗口长短有别，不能按总数排名。

- **A1+C1** 的许可不可用事件减少，累计停车仍增加。修订版 G35 开始排队，前车 tb1 在 G41.2 首次占区，G56.4 已独立确认清空，估计占区 15.14 秒。但原动作 G61.95 取消，缺少在线清空交还证据，tb3 在 G70 撤回。tb1 后续动作也在 G105.78 取消，租约保留到收尾。排队的 35 秒不能全部归为前车实际占道。
- **A2+C2** 修订版的 tb3 在 G85 获准，G94.7 独立确认清空，G99.5 动作成功，G99.8 交还。tb2 在区外等到 G99.8 才获准，G102.6 首次占区，G111.2 确认清空，G121.84 动作成功，G122.1 交还。独立足迹未确认 tb2 从登记的 xmin 侧进入并由 xmax 侧离开，按[通行审计](../../tools/exp08/passage_audit.py)严格交接仍为 0。A1+C2 达标时没有触发预约，不能据此判断预约带来的收益。

### 第六轮工程失败

修订版 A2+C0 的[在线记录](../../local-runs/tb8pns18/d1f1a2c0/t98-online.json)与原始中央收件离线重算一致，181 帧有效，T95 为 73.01 秒，T98 为 74.65 秒，仅供诊断。14 次分配和 12 个动作通过独立核对，[双源监测](../../local-runs/tb8pns18/analysis-d1f1a2c0/summary.json)在实际自主窗口内均合格，未见非地面接触。

G94.65 自主结束，控制器停止派发并保存记录。[受控时钟](../../local-runs/tb8pns18/d1f1a2c0.time-control/coordinator.json)在 G95 仍等待下一拍分配回执，触发 2 秒墙钟进展超时。原退出证明确认停稳、请求闭合与归档完成，但时钟、适配器进程和独立墙钟进展检查失败。保留原退出码 1，不补记合格成绩。

## 环廊房间续跑

[新工单 tb8rns18](../../local-runs/tb8rns18/plan.json)沿用[许可时钟修订版](../../local-runs/tb8pns18/plan.json)后六个位置的 F1、物理种子 213428873 和顺序。会话 2026138101 至 2026138106 依次对应 **A2+C0 → A2+C1 → A1+C2 → A2+C2 → A1+C1 → A1+C0**。双环办公室第六轮原判保留。

[续跑入口](../../tools/exp08/batch_resume.py)仅为本批挂载[停机请求记录](../../tools/exp08/t98_stop.patch)和[时钟补丁](../../tools/exp08/time_stop.patch)。[停派核查](../../tools/exp08/stop_barrier.py)要求同一会话和控制器在 T98 请求后收到 SIGINT、正常退出派发循环，且没有在途回执。证据及时完整时，仅解除后续分配等待。原 2 秒墙钟保护、物理停稳和动作闭合检查保留。[停派边界 5 项](../../tools/exp08/test_stop_barrier.py)和[工单续跑 2 项](../../tools/exp08/test_batch_resume.py)单测通过，三轮实跑记录到解除等待。

**首轮 r1f1a2c0 启动失败。** [三车生成均返回 0](../../local-runs/tb8rns18/r1f1a2c0/startup-spawn-events.jsonl)，随后查询 tb3 的 `gz model -w rl02_loop_chambers_6301 -m tb3 -i` 未正常返回，[退出码为 −15](../../local-runs/tb8rns18/r1f1a2c0/launch.log#L564)。[启动预检超时](../../local-runs/tb8rns18/r1f1a2c0/result.json)，未进入自主，G5.26 属收尾时段，`lifecycle_pause_healthy` 未通过。按[退出记录](../../local-runs/tb8rns18/execution.jsonl)保留 `UNQUALIFIED_PRESERVED`，未分析窗口或释放内存记录。该轮不计覆盖未达。

[获准的同位置启动后继](../../local-runs/tb8rns18/reviews.jsonl)为 r1f1a2c0r，会话 2026138201，原种子和配置不变。按[实际进度](../../local-runs/tb8rns18/progress.jsonl)，六个位置均完成工程核查，5 个双源监测合格，4 个达到 T98。下表各时长均为仿真秒，排队仅计已登记令牌的等待。

| 位置 | 组别 | T95 | T98 | 自主时长 | 分配拍数 | 排队与交接 |
|---|---|---:|---:|---:|---:|---|
| 1 后继 | [A2+C0](../../local-runs/tb8rns18/audit/r1f1a2c0r.json) | 82.56 | 88.81 | 88.81 | 17 | 无预约机制 |
| 2 | [A2+C1](../../local-runs/tb8rns18/audit/r1f1a2c1.json) | 94.09 | 未达 | 120 | 23 | 等 9.10 后获准，方向未核实 |
| 3 | [A1+C2](../../local-runs/tb8rns18/audit/r1f1a1c2.json) | 98.91 | 113.11 | 113.12 | 22 | G85 等待位阻碍进路，拒绝求解结果，未排队 |
| 4 | [A2+C2](../../local-runs/tb8rns18/audit/r1f1a2c2.json) | 100.97 | 105.97 | 105.98 | 21 | 等 11.60 后获准，严格交接 1 次 |
| 5 | [A1+C1](../../local-runs/tb8rns18/audit/r1f1a1c1.json) | 95.81 | 98.31 | 98.32 | 19 | 未触发，原生接触监测缺失 |
| 6 | [A1+C0](../../local-runs/tb8rns18/audit/r1f1a1c0.json) | 未达 | 未达 | 120 | 23 | 无预约机制 |

**同图同分配器配对。** 环廊 A2 相对 C0，C1 的 T95 晚 11.53 秒，T98 未达，C2 两项分别晚 18.41、17.16 秒。A1 的 C0 两项均未达，C2 比 C1 分别晚 3.10、14.80 秒。按 120 秒截尾的 T98 限制用时，相对同组 C0，A2 下 C1、C2 分别为 +31.19、+17.16 秒，A1 下分别为 −21.69、−6.89 秒。双环办公室修订版 A1 下分别为 0、−41.39 秒，A2 的 C0 工程失败不配对。限制用时差不能当作实际命中时差。

### 两次真实排队

两轮均在 G40 求解并推迟 tb1 派发，tb1 在区外等到前车交还才获准。下表使用独立车身足迹的首次占区和确认清空时刻。两轮各自的两车均无共占样本，四个动作均成功且终态回执已核实。

| 组别 | 车 | 获准 G | 占区 G | 清空 G | 动作成功 G | 交还 G | 登记方向核查 |
|---|---|---:|---:|---:|---:|---:|---|
| [A2+C1](../../local-runs/tb8rns18/audit/r1f1a2c1.json#L13465-L13635) | tb2 | 40 | 41.7 | 47.5 | 48.84 | 49.1 | 确认 ymax 入，未确认 xmax 出 |
| A2+C1 | tb1 | 49.1 | 63.7 | 71.8 | 79.00 | 79.3 | 未确认 ymax 入，确认 ymin 出 |
| [A2+C2](../../local-runs/tb8rns18/audit/r1f1a2c2.json#L12200-L12370) | tb3 | 40 | 42.1 | 47.7 | 51.29 | 51.6 | 确认 ymin 入、ymax 出 |
| A2+C2 | tb1 | 51.6 | 58.7 | 66.5 | 74.30 | 74.6 | 确认 ymin 入、ymax 出 |

C1 两车均有实际占区、清空、交还，仍各缺一侧方向证据。C2 两车都按登记方向穿越，后车在前车清空、动作闭合后才进入，双源接触监测完整且未见非地面接触。两轮的前车、资源和路线不同，不能将等待差异归因于求解器。

### 收尾与缺测

- 受控时钟实际写入 `exp08_attempt_barrier_retired` 回执。按自主结束 → 撤销未来分配等待的时刻，[A2+C0 后继](../../local-runs/tb8rns18/r1f1a2c0r.time-control/coordinator.json)为 G108.81 → G110，[A1+C2](../../local-runs/tb8rns18/r1f1a1c2.time-control/coordinator.json)为 G133.12 → G135，[A1+C1](../../local-runs/tb8rns18/r1f1a1c1.time-control/coordinator.json)为 G118.32 → G120。A2+C2 提前结束，未触发撤销。四轮均正常收尾。
- 第五轮 ROS 接触监测合格，未见阳性。[原生记录](../../local-runs/tb8rns18/observe/r1f1a1c1.native.jsonl)显示话题已发布，但 180 墙钟秒内收到 0 包，原因未明。[缺口复查](../../local-runs/tb8rns18/monitor-reviews.jsonl)保留覆盖结果，整窗排除出双源安全和交接证据。没有因缺测重跑。
- [正式放行条件](../../docs/EXP08_COORDINATION_STUDY.md#42-固定通行和探索先导)要求两种预约均有严格交接。C2 的一次通过不能补足 C1 或覆盖既有工程失败。当前未启动正式批次。
