# EXP-03 近段 `FollowPath` 执行验收

在原 S01 十字场景中，三车 G25 的预备目标沿用原 `NavigateToPose`。两条 G55 穿越目标改用直接 `FollowPath`。路径进入路口前须已获原资源租约，整条路径由实时 `merge_map` 车位接到封存的中心线，再在新鲜 TF 下转换到本车 `map`。通过 A0 安全注册后才能提交该 UUID。独立监督记录实际动作状态、取消及终态，结合驱动零速与实际静止完成停机。 [原 EXP-03 专项结果](README.md) · [Nav2 1.1.20 动作定义](https://raw.githubusercontent.com/ros-navigation/navigation2/1.1.20/nav2_msgs/action/FollowPath.action)

| 固定项 | S01 近段工单 |
| --- | --- |
| 地图、起点与种子 | 沿用 `i2`，物理种子 `1008832943`，网络种子 `818420037` |
| 路口资源 | `merge_map` 内 `[-0.30, -0.30, 0.30, 0.30] m` |
| 路径端点 | `tb1` 经 `(0.00, 0.11)` 到 `(1.10, 0.11)`，`tb2` 经 `(-0.11, 0.00)` 到 `(-0.11, 1.10)`，均在此前各自的端点区内 |
| 离区余量 | 名义终点越过相应资源边界 `0.80 m`，扣除 `0.30 m` 足迹、`0.25 m` 目标容差和 `0.12 m` 跟踪管道后，余 `0.13 m` |
| 静态通行 | 轨迹中心线距墙最少 `0.54 m`，扣除几何预算和跟踪管道后，余 `0.074645 m`。实时接驳与地图准入另核验 |

直接 `FollowPath` 以冻结的 DWB 追踪已授权空间路径。控制速度由原 DWB 输出，时序许可由资源执行器决定。原 `SimpleGoalChecker` 的终态仅闭合动作，整车清空仍须独立核对新鲜位姿。在未知最新地图、位姿丢失、实测偏离或动作取消后，观察租约是否持续保留。 [工单生成与静态检查](../../tools/exp03/follow_path_workorder.py) · [现有架构要求](../../docs/EXP01_COORDINATION_DESIGN.md)

## 隔离动作测试

在仅本机可见的独立 DDS 域 119，使用实际 Humble `FollowPath` action 服务器替身和真实 A0 安全登记 socket。已观察到登记先于发送、许可撤销后晚到接受、按同一 UUID 取消、独立 `GetResult=5`、拒绝后续新登记，以及生命周期 PAUSE 桩收到请求。另有运行器替身检查原停机顺序和未取得终态时保留所有权。 [隔离 DDS 测试](../../tools/exp03/follow_path_ros_test.py) · [动作身份和停机监督](../../tools/exp03/follow_path_supervisor.py)

## S01 仿真记录

| 尝试 | 实际运行 | 结论 |
| --- | --- | --- |
| `fp1` | Gazebo G20–140，三车预备目标均成功 | G55 时初版准入误拒 NumPy 标量坐标，两条穿越未派发。Gazebo 和原停机凭据已闭合，运行客户端重启使外部观察停在约 G136.42，闭合验证以独立恢复件保存。 [工单](../../local-runs/e03fp/workorders/fp1.json) · [恢复闭合凭据](../../local-runs/e03fp/recovered-fp1/proof.json) · [原始事件](../../local-runs/e03fp/fp1/controller/allocation-events.jsonl) |
| `fp2` | Gazebo G20–140，原工程资格通过 | 正常位姿来源一致。`tb1` 的共享导航图有一格横跨起点圆盘边界，原优先序下两条穿越均留在队列。 [工单](../../local-runs/e03fp/workorders/fp2.json) · [原闭合](../../local-runs/e03fp/post-exit/fp2/proof.json) · [准入记录](../../local-runs/e03fp/fp2/controller/allocation-events.jsonl) |
| `fpc2` | Gazebo G20–140，原工程和 ROS 接触观测资格通过 | CBS 先行的 `tb2` 已真实运行 `FollowPath`。起步转向时偏离管道，原 UUID 在进入路口前取消。三项预备成功，后车持续等待。 [独立轨迹和动作审计](../../local-runs/e03fp/analysis-fpc2/follow-path.md) · [原闭合](../../local-runs/e03fp/post-exit/fpc2/proof.json) |
| `fp4` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | `tb2` 预备目标加入北向目标航向，三项预备目标成功。随后接收的共享图在北出口路径上留有未知格，整轮无 `FollowPath` 请求。 [准入和位姿审计](../../local-runs/e03fp/analysis-fp4/follow-path.md) · [原闭合](../../local-runs/e03fp/post-exit/fp4/proof.json) |
| `fp6` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | 原停车航向配弧形接驳。三项预备成功。G55 当轮共享图的 `[55,76]` 为未知，仍无 `FollowPath` 请求。 [准入和独立轨迹](../../local-runs/e03fp/analysis-fp6/follow-path.md) · [原闭合](../../local-runs/e03fp/post-exit/fp6/proof.json) |
| `fp8` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | `tb2` 获准执行弧形短段，G55.01 接纳，G57.50 偏差 0.1213 m，同 UUID 取消。三项预备成功，先行车在进区前停住，租约保留，后车未获放行。 [轨迹与资格](../../local-runs/e03fp/analysis-fp8/report.md) · [动作证据](../../local-runs/e03fp/analysis-fp8/follow-path-evidence.json) |
| `fp10` | `STOPPED_WITH_CLOSURE`，原自主窗口 G20–89.11，仅保留事件证据 | `tb2` 成功完成停车区对向及直线短段穿越，G65.50 交还租约。它的停车位置仍太靠近西侧车的扫掠路径，G70 邻机净空门拒绝后车。随后原 A0 网关收件超时提前结束。 [动作及轨迹审计](../../local-runs/e03fp/analysis-fp10/follow-path.md) · [原闭合](../../local-runs/e03fp/post-exit/fp10/proof.json) |
| `fp11` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | 位姿撤去工单在 `tb2` 自车 SLAM 的占据格 `[48,31]` 被拦。整轮未生成穿越 UUID，G94.10 注入窗口到期。按实际公共坐标回查，G31.60 已出现该占据值，早于 G40 对向。 [原闭合](../../local-runs/e03fp/post-exit/fp11/proof.json) · [故障工单](../../local-runs/e03fp/workorders/fp11.json) · [栅格历史](../../local-runs/e03fp/fp11-own-cell-history.json) |
| `fp11r` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | 原工单复跑触发位姿撤去。`tb2` 按原 UUID 取消，车身减速入区后仍占区。租约持有至收尾，`tb1` 等待 85 仿真秒且无穿越 UUID。 [独立足迹、等待与接触](../../local-runs/e03fp/analysis-fp11r/report.md) · [原闭合](../../local-runs/e03fp/post-exit/fp11r/proof.json) |
| `fp12` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | 增加同租约内 G75 远端停放工单。先行 `FollowPath` 的实时共享图在出口扫掠范围发现未知格 `[54,74]`，因此两条穿越和远端停放均未执行。 [工单](../../local-runs/e03fp/workorders/fp12.json) · [原闭合](../../local-runs/e03fp/post-exit/fp12/proof.json) · [实时栅格复核](../../local-runs/e03fp/fp12-passive-exit-band.json) |
| `fp13` | Gazebo G20–140，原工程、ROS 和主 Gazebo 接触观测资格通过 | 7/7 目标成功，包括两条直接 `FollowPath` 和同租约远端停放。前、后车分别在 G82.30 和 G94.30 交还租约。 [工单](../../local-runs/e03fp/workorders/fp13.json) · [原闭合](../../local-runs/e03fp/post-exit/fp13/proof.json) · [独立报告](../../local-runs/e03fp/analysis-fp13/report.md) |

`fp1` 的现场 `/peer_keepout_state` 与 HQ 里程计加 TF 得到的位置在亚毫米内一致。用 Humble 实际转换函数复现了 `numpy.float64`，复跑版本在 ROS 测量边界做浮点转换，封存工单仍按原类型校验。用 `fp1` 的实际收件栅格回放，`tb1` 的共享导航图有六个走廊占据格完全落在已停车的初始圆盘，原自车地图及圆盘外路径通过检查。`tb2` 的 G61.6 自车图与共享导航图均通过原严格检查。 [位姿与地图原始包](../../local-runs/e03fp/fp1/bag/metadata.yaml)

回放 G55 前的实际栅格显示六个源格的最远角点距车体中心 0.2444 m，重叠的局部代价格最高 41、全局代价格最高 40。复跑明确启用一个 S01 起点保护范围内的准入规则，只处理完全落在当前 0.25 m 车体圆盘的共享图占据格。两份实际 Nav2 代价图在源时刻对齐、源和收件年龄都在 1 仿真秒以内，并逐格满足本次先导的 `0–55` 阈值。原地图、机器人参数和起终点继续沿用已封存数据。 [逐格回放证据](../../local-runs/e03fp/fp1-costmap-replay-g55-g60.json) · [实际复跑工单](../../local-runs/e03fp/workorders/fp2.json)

`fp2` 的 G55 双来源车位差约 0.00000054 m，正确通过位姿核对。实际 `/tb1/shared_navigation/link_map` 的 `[26, 52]` 格为占据，在 G65.2 被动观察时四角距起点中心约 0.235–0.286 m，跨过 0.25 m 边界，按原条件保留阻塞。G88 的南侧车 own 和 link 图都通过严格扫掠检查，使用既有 CBS 先行顺序可单独施测南侧穿越。随后原占据与门禁仍按实际收到的最新地图求值。 [被动复核](../../local-runs/e03fp/fp2-passive-map-debug.json) · [CBS 顺序工单](../../local-runs/e03fp/workorders/fpc2.json)

![fp2 的原始拒绝栅格、候选中心线及独立实测车位](follow-path-preflight.png)

`fpc2` 的 A0 登记先于 G55 的实际发送。G55.01 接纳并于 G55.10 进入跟踪，车位偏离量在 G56.40 达到 0.1318 m，高过 0.12 m 管道阈值。Nav2 在 G56.41 以同 UUID 结束，原始状态为 `5`（取消）。真值独立复核的最大偏离为 0.1385 m，取消时及此前均未进入路口。先行车租约持续到收尾，后车没有穿越 UUID。ROS 窗内零接触。主 Gazebo 接触流等包超时，单列的辅助流在 G20–140 有 120,001 个不同源时刻、最大采样间隔 1 ms，保留的非地面接触为零。 [动作与停机审计](../../local-runs/e03fp/analysis-fpc2/follow-path-evidence.json) · [闭环与接触观测](../../local-runs/e03fp/analysis-fpc2/report.md)

![fpc2 已授权路径、独立车身轨迹和取消位置](follow-path-first-cancel.png)

`fpc2` 在 G56.400 申请取消后，驱动到 G56.508 才首次消费零速。真实车体到 G57.500 才进入连续低速，距取消点净移动约 0.064 m。这个实例表明取消、驱动收零和车体停住是三个事件。车端 Gazebo 驱动保留上条命令直至收到替代值，独立命令门需要存活监督和实际零速路径，单轮观测不足以确定停止距离上界。 [冻结驱动源码](../../../../base-01-econ/workspace/src/base01_diff_drive/src/gazebo_ros_diff_drive.cpp#L574) · [实际驱动消费记录](../../local-runs/e03fp/fpc2/drive_diagnostics.csv)

`fp4` 的首个阻塞共享格 `[57,65]` 位于 `merge_map` 中北侧约 `y=0.725–0.775 m`。晚时刻的原自车 SLAM 仍将对应处记作未知，另一未知格在实时全局代价图中为 99。换目标点无法用这些观测补齐通行证据。弧形工单改用 `fpc2` 原停车航向，在路口前调整接驳，出口和 0.12 m 管道均沿用。`fpc2` G55 实际收件的共享图与自车图都允许该弧形路径。按封存墙体，弧形接驳最小壁距为 0.520 m，额外安全余量为 0.055 m。 [现场栅格复核](../../local-runs/e03fp/fp4-passive-source-coverage.json) · [源时刻弧形路径回放](../../local-runs/e03fp/fpc2-arc-replay.json)

`fp6` 在相同物理种子下的共享图出现了另一未知格，对应北出口外的 `y=1.275–1.325 m`。当轮较晚实际收到的栅格允许同一路线的北侧终点在 `y=0.82–0.85 m`，`y=0.86 m` 及更远仍被拦下。最近的 `y=0.82 m` 位于原 `NavigateToPose` 北侧目标区边缘。短段工单以它为精确目标保留原扫掠和跟踪门，并单独封存为测量离区试验。这个终点扣除 0.25 m Nav2 到达容差后无法静态保证完全离区，只有真实 UUID 终止后连续新鲜的整车清空样本才能交接。 [当轮被动栅格检查](../../local-runs/e03fp/fp6-passive-exit-band.json) · [短段工单](../../local-runs/e03fp/workorders/fp8.json)

`fp10` 在保留 G25 预备动作后，于 G40 加入停车位对向。真值观测到 `tb2` 转向 1.202 rad，中心最大位移 2.83 mm。直线短段的独立轨迹最大偏差为 0.0439 m，车身首次进入保护区为 G57.90，连续离区样本为 G61.60 和 G61.70。同一 UUID 于 G65.19 成功，运行时随后三份位姿确认，G65.50 交还。西侧车需要 0.720 m 的邻机净空，G70 实际只有 0.497 m。后车一直未派发。网关超时发生在这些动作之后，整轮单列为提前结束。 [对向轨迹](../../local-runs/e03fp/analysis-fp10/reheading.png) · [关闭及独立离区证据](../../local-runs/e03fp/analysis-fp10/follow-path-followup.json)

![fp10 首次验证通过的短段及停放位置](follow-path-first-crossing.png)

### 位姿不可用的故障试验

`fp11r` 在 G57.20 有效控制权下撤去协调器读取的位姿一秒。原 ROS 位姿仍由独立观察器和原系统接收，地图保持可用。G57.70 超过 0.50 秒检查门后，系统按同一 UUID 发取消，独立动作终态 G57.71 为 `5`。运行时的保守占用在终态就已成立。Gazebo 真值的带朝向车身在 G58.00 首次观测到入区，表明终态之后还发生了实质位移。后车的 G55–140 等待期间没有接到穿越 UUID。完整 ROS 车身监测和 Gazebo 原生接触流均记录零合格接触事件。 [逐事件与独立监测](../../local-runs/e03fp/analysis-fp11r/report.md) · [故障注入和动作原日志](../../local-runs/e03fp/fp11r/controller/allocation-events.jsonl)

![位姿故障后原租约、真实占用和后车等待](follow-path-pose-loss.png)

### 下游停车位与后车交接

`fp10` 显示车身离开路口后仍可能挡住下一条路径。`fp12` 将先行穿越和北侧远端停放编入同一租约。先行原 `FollowPath` 成功、已实际进入过保护区且新鲜足迹确认区内无人后，才允许独占租约内的 `NavigateToPose` 停放动作。停放终态后重新采足迹清空样本，后车获租约前还要独立检查完整路径净空。 [同租约运行入口](../../tools/exp03/follow_path_dispatch.py) · [封存工单](../../local-runs/e03fp/workorders/fp12.json)

`fp12` 的阻塞格在北出口外约 `y=1.178–1.228 m`。该轮收到的栅格允许北侧短段终点横向移至 `(0.04, 0.82)`。这个点在原北侧目标区内，通过 `fp10`、`fp11r` G55 收件栅格和 `fp12` 被动收件栅格的已知净空复核。新工单保持原 0.12 m 跟踪阈值及原机器人和地图参数，采用相同横向坐标的远端停放目标。 [被动收件网格](../../local-runs/e03fp/fp12-passive-exit-band.json) · [历史原收件回放](../../local-runs/e03fp/fp12-alternate-endpoint-replay.json) · [补测工单](../../local-runs/e03fp/workorders/fp13.json)

`fp13` 的 `tb2` 直接路径于 G55.01 接纳，G65.05 成功结束。它持有原租约继续执行北侧停放，原生 `NavigateToPose` 停放动作于 G82.05 成功，实际清空通过三份新鲜样本后于 G82.30 释放。`tb1` 在 G85 获准、G85.01 接纳，G94.07 原 `FollowPath` 成功，于 G94.30 交还第二份租约。短段和远端停放是这一轮工单的真实变量，前期固定端点结果用于描述机制与行为。 [动作与租约原日志](../../local-runs/e03fp/fp13/controller/allocation-events.jsonl)

独立带朝向车身观测到 `tb2` 和 `tb1` 首次入区分别在 G57.90 和 G89.00，两组连续清空证据分别为 G61.70 和 G92.50。全窗口双车共占 0 s，两台穿越车之间的最小主车身净空为 0.662 m。ROS 车身监测记录 0 次机器人/障碍物接触，Gazebo 原生视角保留的非地面接触为 0。两条直接动作的接纳和终态均与各自 A0 登记 UUID 对齐，物理停止和动作所有权清空通过原检查。 [独立轨迹与接触](../../local-runs/e03fp/analysis-fp13/report.md) · [交接证据](../../local-runs/e03fp/analysis-fp13/handoff-evidence.json) · [直接动作审计](../../local-runs/e03fp/analysis-fp13/follow-path-evidence.json)

![两辆机器人在原租约停车后依次通过路口的独立观测](follow-path-handoff.png)

## 紧凑 Rooms 场景

历史对照 `s04r07` 使用同版 F0、确定性分配和 C0。中央 T90/T95 为 102.84/110.34 仿真秒，三车路程分别为 18.92、16.70 和 4.05 m。起始覆盖样本未通过质量条件，完整窗口 AUC 缺值。上述数值是原单轮结果。 [基线曲线、路程和数据口径](../exploration-exp02/README.md#8-原紧凑房间的探索复现)

按原轨迹和请求复盘，H1.1 的房间门洞能区分计划尝试与真实占用。`tb2` 在 G35 申请的目标有到门路线，G61.17 停滞取消，实体未进保护区。`tb1` 的 G40 目标在 G54.19–56.11 有实际门洞占用，G68.25 成功。H1.1 保护门洞和两侧停车位，阶段候选为门前停车、租约穿越、继续原探索目标。原探索目标与令牌在各阶段保留，只有最终一段的真实终态才推进原探索任务。 [历史原日志](../../local-runs/e02/s04r07/controller/allocation-events.jsonl) · [分段准入](../../tools/exp03/exploration_segments.py) · [独立路径认证](../../tools/exp03/exploration_certificate.py) · [动作归属](../../tools/exp03/exploration_children.py)

Rooms 专用启动入口把三台车的 `velocity_smoother` 和 `behavior_server` 速度输出接到车端命令门。A0 原安全节点直接发布零速，底盘接口保持原样。普通动作及恢复命令靠近门洞或停车位时，车端检查本车姿态、足迹和停距。带租约的穿越只接受当前 `FollowPath` UUID 的控制分支。最终段必须重新认证至原探索目标，且绕开已释放的门洞。 [仿真启动接线](../../tools/exp03/rooms_launch.py) · [原 HQ 生命周期接入](../../tools/exp03/rooms_hq.py) · [车端许可与命令门](../../tools/exp03/exploration_relay.py)

### 停止与定位标定

同一 Rooms 世界的南侧隔离区域用于前进后紧急零速的测量。三车使用原始底盘和 Nav2，标定起点采用平行车道、零初始偏航。独立 Gazebo 轨迹只参与评价。历史 `s04r07` 在门洞 0.75 m 内有 80 个可对齐位置样本，最大 XY 差 0.0211 m，计入采样时间余量后 0.0395 m。这组历史样本不提供偏航误差。较早 1.25 m 范围的独立最近采样复核则得到 0.0889 m 最大位置差，须同时保留两种取样口径。 [窄范围复核与标定指标](../../local-runs/e03hcal/analysis-c07-calibration.json) · [较宽范围定位复核](../../local-runs/e03fp/s04r07-h1-pose-audit.json)

| 尝试 | 观测与结局 |
|---|---|
| `c01`–`c03` | 非零出生偏航超出原启动入口。改成零偏航后的两个版本分别未投入运行、在恢复节点的四个速度端点发现阶段停止。 |
| `c04` | 三车的远端在自有 SLAM 栅格中未被验证为可通行。无 Nav2 动作，独立记录保留。 |
| `c05`–`c06` | 改用已知端点，分开发车后进入 Nav2 的动作由 2 个增至 3 个。车端坐标转换仍未提供可靠位姿，两个工单都得到 0 次合格实速触发。 |
| `c07` | 恢复坐标样本。 `tb2`、`tb3` 分别在实测 0.25977、0.25932 m/s 触发停机，驱动器分别在 0.010、0.032 仿真秒后消费新零速。两车在触发前都有底盘收到零速的间断，`tb1` 的底盘没有消费正向目标。按预定稳态条件三次均不合格。 |
| `c08` | 原运行器完成整个合格窗口。三次停距子试验中，`tb3` 通过预定稳态与停止检查。独立观察器记录到 `tb2`、`tb1` 的正向速度，两个底盘的消费序号却分别停在 3458、3452，均未建立合格触发。 |
| `c09` | 原运行器完成整个合格窗口。三台车均证实实际消费零速和正向速度。`tb2` 通过稳态与停止检查，含取样余量的停距为 0.1054 m。`tb1`、`tb3` 在 Nav2 子动作反复切换的过程中未形成连续稳态窗口。 |
| [`c10`](../../local-runs/e03hcal/analysis-c10-calibration.json) | 固定直线标定完成 120 仿真秒合格窗口。三车分别发生 26、31、31 次命令过期，间歇零速打断连续 0.40 秒的稳态条件，三次均到时停止，合格触发 0/3。 |
| [`c11`](../../local-runs/e03dec12/driver-logs/c11.observe.log) | 从符号链接路径启动，导致 `bwrap` 无法找到 ROS 根文件系统。仿真主进程启动前失败，无停距样本。 |
| [`c11r`](../../local-runs/e03dec12/analysis-c11r-calibration.json) | 从工作区真实路径重启。三车均在约 0.26 m/s 实速下触发停止，3/3 通过稳态、停距和定位检查。标定期间没有 Nav2 请求。 |

`c07` 两个高速度触发给出的含采样余量位移分别是 0.1061 和 0.1125 m，保留作诊断。结束取证后提前停止，原运行器记录提前结束及受控时钟封存告警。后续按源时间保持 SLAM 的最新有效地图修正，用独立的新鲜里程计给出车身位姿。地图修正的仿真时间上限保持 0.25 秒，控制时钟、速度命令和里程计仍各有独立的新鲜度约束。 [运行清单](../../local-runs/e03hcal/execution.jsonl) · [标定原始事件](../../local-runs/e03hcal/c07/exploration-relay.jsonl) · [逐车评价](../../local-runs/e03hcal/analysis-c07-calibration.json)

`c08/tb3` 从实速触发到驱动器消费新零速是 0.024 仿真秒。真值轨迹自触发时刻的最大位移为 0.0374 m，计入 0.12 秒位姿年龄及取样余量后为 0.1106 m。另两次的停止条件未实际承受高速运动。两次故障说明 ROS 主题上的速度输出与底盘实际消费应分开核验。 [逐车评价](../../local-runs/e03hcal/analysis-c08-calibration.json) · [原底盘消费日志](../../local-runs/e03hcal/c08/drive_diagnostics.csv) · [原工程资格](../../local-runs/e03hcal/post-exit/c08/proof.json)

![同一工单三台车的速度主题、底盘消费、实测轮速及命令序号](rooms-drive-c08.png)

`c09` 按实际消费证据确认首个非零命令及其停止。车端待机时不再持续刷零，撤销运动时立即发布零速并在未确认消费期间限频重发。已观测的命令传递故障及其触发时序保留。 `c09` 验证了新的观测门，尚未完成三台车的停距门。随后在同一隔离区域使用固定直线速度逐车标定，保留原安全链、底盘和独立观测。 [C09 逐车评价](../../local-runs/e03hcal/analysis-c09-calibration.json) · [C09 原始接收与停止事件](../../local-runs/e03hcal/c09/exploration-relay.jsonl) · [直线标定工单](../../local-runs/e03hcal/direct-straight-stop-workorder.json)

`c10` 后，[车端标定命令](../../tools/exp03/exploration_relay.py)的发送周期从 0.05 缩短到 0.02 仿真秒，命令过期阈值保持 0.25 墙钟秒。`c11r` 实测仿真速率约为实时的 1/4。下表以实速触发为计时起点，零速延迟取自[底盘首次消费新零速的记录](../../local-runs/e03dec12/c11r/drive_diagnostics.csv)。停距计入最多 0.12 仿真秒的位姿年龄和 0.042 m 的采样余量，定位误差也计入时间对齐余量。

| 车辆 | 零速延迟（仿真秒） | 触发后最大位移（m） | 含余量停距（m） | XY 误差（m） | 偏航误差（rad） |
|---|---:|---:|---:|---:|---:|
| `tb1` | 0.018 | 0.0358 | 0.1082 | 0.0269 | 0.0988 |
| `tb2` | 0.040 | 0.0415 | 0.1147 | 0.0227 | 0.0912 |
| `tb3` | 0.002 | 0.0325 | 0.1049 | 0.0231 | 0.0878 |

最大停距比 0.12 m 限值低 **5.3 mm**。三车共 301 个定位样本全部对齐，XY 和偏航误差均低于 0.05 m 和 0.20 rad 的限值。结论仅适用于本次隔离车道的稳态直行和车端置零，不能据此推定转弯、倒车或恢复动作的最坏停距。三个制动窗口均缺少原生接触流采样，接触检查仅覆盖 ROS 碰撞传感器和采样几何净空。 [触发记录](../../local-runs/e03dec12/c11r/exploration-relay.jsonl) · [逐车评价](../../local-runs/e03dec12/analysis-c11r-calibration.json) · [工程资格](../../local-runs/e03dec12/post-exit/c11r/proof.json)

### Rooms 配对探索

2026 年 12 月 12 日，`r01` 与历史 `s04r07` 在相同的紧凑 Rooms 世界、起点和种子下，沿用 F0、确定性分配及 ROS 直连 A0。两个窗口均完整运行 120 仿真秒。**H1.1 未通过穿越验收**。`r01` 三车均未进入门洞，中央覆盖未达 T90 或 T95。该结果限于这一组配对。 [配对数据](../../local-runs/e03room12/comparison-r01/comparison.json) · [独立轨迹与工程资格](../../local-runs/e03room12/analysis-r01/summary.json)

| 工单 | 末次质量有效中央覆盖（自主后时间） | T90 / T95（仿真秒） | 全窗 AUC | 三车路程 tb1 / tb2 / tb3（m） |
|---|---|---|---|---|
| `s04r07` C0 | 97.23%（119.09 s） | 102.84 / 110.34 | 缺值 | 18.92 / 16.70 / 4.05 |
| `r01` H1.1 | 75.61%（119.07 s） | 均未达 | 缺值 | 0.80 / 0.79 / 13.18 |

两轮自主起点的中央覆盖样本均未通过质量检查，无法计算全窗 AUC。图中横轴从自主开始计时，下文 G 为仿真绝对时间，自主从 G20 开始。

![同起点、同种子的 C0 与 H1.1 质量有效中央覆盖曲线](rooms-r01-coverage.png)

**门洞占用与等待**　基线 `tb1` 在 G54.19–56.11 占用门洞，C0 未启用预约。`r01` 没有门前停车确认、租约授予或车身入门记录，无法计算停车到获准穿越的等待时间，不能记作零等待。两轮 ROS 碰撞监测流均合格，均未观察到接触。`r01` 的 Gazebo 原生接触流合格，未观察到非地面接触。基线原生流未达覆盖要求，不能用于两轮原生接触比较。

**门前派发**　[原分配与认证事件](../../local-runs/e03room12/r01/controller/allocation-events.jsonl)记录 30 次意向，7 次派发、23 次暂缓。10 次穿越意向均暂缓，其中 1 次接近段超长，5 次未能确认前序运动状态或共同坐标系位姿，4 次因共享导航图阻塞而未通过门前路径认证。另有 11 次标为 `clear` 的路线触及保护区，2 次缺少局部路线。

四次认证均涉及 `tb1`。G40 的共享图阻塞格为 `[45,43]`，G45、G120、G125 均为 `[35,40]`。本轮沿用 S01 的局部、全局两层代价图共同核验起步格，保留本车 SLAM 的否决权。后三次局部代价为 0，全局代价为 58，超过阈值 55，起步格未获放行。复盘应先核对这些时点的共享图、两层代价图与车体投影。 [起步格核验](../../tools/exp03/follow_path_dispatch.py)

### Rooms 收尾

`s04r07`（C0）和 `r01`–`r06` 共用地图、起点和同一组种子。六次 H1.1 试验均完成 120 仿真秒，均未达中央 T95，只有 `r03` 达到 T90。起始覆盖样本质量无效，全窗 AUC 缺值。六轮均无车身进入 H1.1 门洞，**穿越验收未通过**。这些工单没有增加独立种子数。

![Rooms 同种子七轮中央有效覆盖曲线，两图共用历史 C0 基线](rooms-coverage-comparison.png)

| 工单 | 末次有效中央覆盖（自主后时间） | T90 / T95（仿真秒） | 三车路程 tb1 / tb2 / tb3（m） | 最小车身净空（m） |
|---|---|---|---|---:|
| [`r02` 分段 FollowPath](../../local-runs/e03finish/comparison-r02/comparison.json) | 72.89%（119.16 s） | 均未达 | 1.58 / 12.07 / 11.26 | 0.217 |
| [`r03` 原 NavigateToPose 持租约](../../local-runs/e03finish/comparison-r03/comparison.json) | 91.12%（119.18 s） | 114.18 / 未达 | 1.48 / 15.60 / 1.17 | 0.216 |
| [`r04` 原配置复跑](../../local-runs/e03finish/comparison-r04/comparison.json) | 89.72%（119.08 s） | 均未达 | 5.44 / 10.90 / 13.46 | 0.218 |
| [`r05` 允许同车接续一次](../../local-runs/e03finish/comparison-r05/comparison.json) | 84.56%（119.09 s） | 均未达 | 5.07 / 9.43 / 12.33 | 0.210 |
| [`r06` 补采局部路线](../../local-runs/e03finish/comparison-r06/comparison.json) | 85.59%（119.27 s） | 均未达 | 13.53 / 9.22 / 2.86 | 0.210 |

**接触证据**　`r02`–`r04` 的 ROS 碰撞监测与 Gazebo 原生接触流均合格。`r05` 仅 ROS 流合格，原生流只记录到 G34.389。`r06` 仅原生流合格，三台车的 ROS 碰撞主题各收到 1,199 条空消息，各缺一个序号，不能据此认定全窗无接触。各轮合格流均未观察到非地面接触。 [r05 流覆盖](../../local-runs/e03finish/analysis-r05/summary.json) · [r06 流覆盖](../../local-runs/e03finish/analysis-r06/summary.json)

**`r01` 离线回放**　用原记录重建 G40 的地图、变换和起步格证据。直线仍被 `[45,43]` 阻挡，中点横移 0.05、0.10 或 0.15 m 的三条折线均通过该时点的路径认证。G45、G120、G125 另有起步格 `[35,40]` 受阻。回放只验证当时的几何可行性。 [G40 认证](../../local-runs/e03finish/replay/G40.json) · [四个时点的阻塞格](../../local-runs/e03finish/replay/out.log)

**`r02` 门前跟踪**　G40 和 G45 的直线都通过认证。`tb1` 的跟踪带半径为 0.16 m，扣除 0.12 m 停距后仅余 0.04 m。G42.20 和 G47.30 暂停前最近的运行位姿偏离路径分别为 0.0432 和 0.0491 m。两次均按实际 UUID 取消，分别于 G42.21、G47.31 收到状态 5。G95 至 G130 的八次重试中，直线和两条折线均被共享图 `[45,38]` 阻挡，未确认门前停车。 [动作与位姿](../../local-runs/e03finish/r02/controller/allocation-events.jsonl) · [独立轨迹](../../local-runs/e03finish/analysis-r02/summary.json)

**`r03` 取消后持有租约**　G45 唯一获租的是 `tb1` 一条仅涉及南侧停车区的路线，方向为 0。G46.18 接受原导航目标，A0 确认请求、接受和终态，车端有 116 次同 UUID、同租约的速度转发记录。进度保护因停滞请求取消，G74.87 返回状态 5。该车后续 13 次意向等待清空，其中 G105、G120、G125 三次为穿越意向。窗口截止时仍未释放，取消后已持有至少 65.13 仿真秒。 [分配与租约](../../local-runs/e03finish/r03/controller/allocation-events.jsonl) · [车端转发](../../local-runs/e03finish/r03/exploration-relay.jsonl) · [进度保护](../../local-runs/e03finish/r03/controller/nav-progress-guard.json)

末次 HQ 位姿（G139.97）与邻机消息中的源位姿（G139.876）计算出的三车中心至最近保护框距离分别约为 0.4251、9.6286、0.8440 m。独立 Gazebo 末次采样分别为 0.4256、9.5952、0.8478 m。只有 `tb1` 尚未满足南侧停车框的 0.43 m 清空条件。取消后至截止的 652 个独立样本中，其中心至框距离为 0.4247–0.4256 m。车身已在框外，计入停距仍差约 4–5 mm。原动作终止后该车无法再凭原 UUID 移动，新任务又须等清空，故未形成交接。 [邻机坐标](../../local-runs/e03finish/r03/peer-keepout.jsonl) · [独立观测](../../local-runs/e03finish/observe/r03.jsonl) · [清空逻辑](../../tools/exp03/exploration_nav_lease.py)

**`r04` 原配置复跑**　沿用 `r03` 的工单配置。`tb1` 的三个目标均取消，三车没有全部取得首次成功，共享导航图未激活。15 次意向中，首拍 3 条路线均未触及保护区，之后 12 次无局部路线记录，10 次按普通目标派发，2 次因接近保护区暂缓。全窗未申请门洞租约，无法评价租约穿越。 [分配与终态](../../local-runs/e03finish/r04/controller/allocation-events.jsonl) · [独立轨迹](../../local-runs/e03finish/analysis-r04/summary.json)

**`r03` 接续回放**　[`r05` 的规则](../../local-runs/e03finish/r05-src/exploration_nav_lease.py)允许原动作取消或中止后，同一台车保留独占权，按下一次 F0 选出的不同目标接续一次。接续前须确认停车、车身已离开所有保护框、门洞满足含停距的净空条件，且仅停车区仍受停距余量影响。接续使用新令牌和新 UUID，不向其他车放行。[原记录回放](../../local-runs/e03finish/replay/r03-pocket.json)分别按同一时刻收件前、收件后取样，两种顺序均在 G85 首次允许接续一条 `clear` 路线。该结果仅说明具备派发条件。

**`r05` 同车接续未触发**　`tb1` 和 `tb2` 的首个目标分别在 G52.09、G58.08 取消。`tb2` 随后成功，`tb1` 窗内没有成功记录，共享导航图未激活。21 次意向中，首拍 3 次有完整路线，之后 18 次均无局部路线记录，其中 8 次普通派发、10 次暂缓。没有获租或接续事件。 [分配与终态](../../local-runs/e03finish/r05/controller/allocation-events.jsonl) · [轨迹与原生接触覆盖](../../local-runs/e03finish/analysis-r05/summary.json)

`r04`、`r05` 均受同一条件影响。首拍后，[活动路径检查](../../net01/active_route_guard.py)和[同拍路径协调](../../net01/room_coordination/route_admission.py)均依赖共享导航图激活。激活前 [F0](../../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py) 对局部导航栅格只求代价，未保存局部最短路前驱，故[原路线采集器](../../local-runs/e03finish/r05-src/exploration_shadow.py)没有可提取的折线。此时路线缺失不能解释为局部路径不可达。

**`r06` 补采局部路线**　在原 F0 局部代价计算中保留前驱，沿用原候选、掩码和已有路径否决条件。22 次意向均取得路线，9 次普通派发、13 次暂缓。4 次目标落在保护范围内，9 次未通过新鲜度与静止联合检查。未获得租约，未触发同车接续。 [取路代码快照](../../local-runs/e03finish/r06-src/exploration_shadow.py) · [原始意向](../../local-runs/e03finish/r06/controller/allocation-events.jsonl)

其中 `tb2` 在 G50、G55、G60 提出三次穿越意向。该车已静止，但当拍实收邻机状态的里程计源时间分别为 G49.878、G54.876、G59.874，对应年龄 122、124、126 ms，分别超过 120 ms 上限 2、4、6 ms。提前 10 ms 复核时共同状态合格，原判仍按实际决策时刻保留。三次均未进入穿越执行阶段。 [邻机原始状态](../../local-runs/e03finish/r06/peer-keepout.jsonl) · [决策与位姿收件](../../local-runs/e03finish/r06/controller/allocation-events.jsonl)

### Rooms 断续停车修复

**`r07` 和 `r08` 均完成 120 仿真秒窗口，达到中央 T95，各核实一次 `tb1` 持租约穿越 H1.1。** 三车首目标均成功，共享导航图分别在 G36.33、G36.48 激活。修复前 `r06` 的 `tb2` 首目标取消，至 G81.60 才激活共享导航图。

**`r06` 故障定位**　按各车已接纳的导航动作区间，累计[车端命令门](../../local-runs/e03finish/r06/exploration-relay.jsonl)相邻两次判定切换之间的仿真时长。地图变换不满足时效要求（`tf_window`）约占 47.55 车秒，中央许可不可用（`permit_unavailable`）约占 47.60 车秒，后者有 46.23 车秒与[中央选点计算](../../local-runs/e03finish/r06/controller/allocation-events.jsonl)重叠。这些判定时长不能与底盘零速时长相加，时间重叠也不足以证明单项因果。[`r07`](../../local-runs/e03fix/r07/exploration-relay.jsonl) 和 [`r08`](../../local-runs/e03fix/r08/exploration-relay.jsonl) 均未记录 `tf_window`。

两轮沿用 `r06` 的 F0、确定性选点和原导航，按[同一工单](../../local-runs/e03fix/transit.json)同时启用三项改动。[车端](../../local-runs/e03fix/r07-src/exploration_relay.py)把动态 TF 订阅队列深度从 30 缩到 3，减少旧变换积压。对于远离门洞与停车区、已有合法导航动作的普通行驶，车端可在核实 UUID、位姿、剩余净空和时限后短时续行。[中央](../../local-runs/e03fix/r07-src/exploration_nav_lease.py)允许符合条件的原目标在下一决策时刻前等待新鲜共同位姿。两轮均实际触发远区续行，未触发等待新鲜位姿后再派发或同车接续。

![C0、r06、r07、r08 的中央有效覆盖曲线、底盘零速目标时长占比和非零转零次数](rooms-drive-fix.png)

| 工单 | 中央 T90 / T95（仿真秒） | 末次有效覆盖 | 零速目标时长 / 动作时长（车秒） | 零速占比 | 非零转零次数 |
|---|---|---:|---:|---:|---:|
| [C0 基线 `s04r07`](../../local-runs/e03fix/comparison-r07/comparison.json) | 102.84 / 110.34 | 97.23% | 11.622 / 273.44 | 4.25% | 54 |
| [`r06` 修复前](../../local-runs/e03finish/r06/drive_diagnostics.csv) | 均未达 | 85.59% | 111.314 / 231.91 | 48.00% | 912 |
| [`r07` 修复后](../../local-runs/e03fix/comparison-r07/comparison.json) | 84.00 / 87.75 | 99.87% | 60.016 / 258.25 | 23.24% | 671 |
| [`r08` 同条件复跑](../../local-runs/e03fix/comparison-r08/comparison.json) | 74.24 / 79.24 | 99.87% | 41.762 / 266.00 | 15.70% | 725 |

[底盘统计](../../tools/exp03/rooms_compare.py)按每个 `NavigateToPose` UUID 从实际接纳到终态或窗口截止分别计算，再累加三车时长。底盘消费的线速度与角速度目标同时为零时计入零速时长，按相邻驱动采样间隔积分，切换次数按 UUID 分段。零速目标持续时间与车身实际静止时间有别。`r08` 比 `r07` 零速占比更低，转零次数却更多。两轮断续停车仍多于 C0。

**穿越与释放**　下表使用绝对仿真时刻 G，自主窗口从 G20 开始。两轮均为 `tb1` 从南向北通过，A0 登记、实际接纳、同 UUID 转发与成功终态相符，独立轨迹确认车身穿过门洞、其他车保持在保护区外。原目标终态后取得连续清空样本才释放租约。中央达到 T95 的时刻另列。

| 原动作记录 | 获租 | 接纳 | 车身占门 | 动作成功 | 清空释放 | 中央达 T95 |
|---|---:|---:|---:|---:|---:|---:|
| [`r07`](../../local-runs/e03fix/r07/controller/allocation-events.jsonl) | 40.00 | 41.27 | 51.54–53.35 | 92.19 | 92.80 | 107.75 |
| [`r08`](../../local-runs/e03fix/r08/controller/allocation-events.jsonl) | 40.00 | 40.96 | 51.94–54.11 | 73.15 | 74.10 | 99.24 |

两轮 ROS 碰撞监测合格，均未观察到接触。[`r07` 原生流](../../local-runs/e03fix/analysis-r07/summary.json)合格，未观察到非地面接触。[`r08` 原生流](../../local-runs/e03fix/analysis-r08/summary.json)仅记录至 G111.461，缺少全窗证据。四个工单共用同一地图、起点和种子。结果支持本次联合改动下的成功穿越，无法分离各项改动的效果，也未验证反向穿越、取消后接续或实机安全性。
