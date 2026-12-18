# EXP-01｜实跑架构与基线取证

主执行文档见 [NEXT_STAGE_EXPLORATION_PLAN.md](../NEXT_STAGE_EXPLORATION_PLAN.md)。审计基于 2026-12-10 GitHub `main` 与本机 HEAD 一致的 `8ff11ea370ea13cb646ef435697d38584fdeef5b`，也是 `MR3-STAGE-V2-COMMUNICATION-v1.0.0` 指向的提交。原阶段导航标签 `MR3-NAVIGATION-STAGE-v2.0.0` 指向 `2cfbbb5d8a2bc5d59449a3ed140d5483944b3c40`。本机 `origin` 是历史策略发布副本，当前主线的上游为 `github/main`。[导航发布](releases/navigation-stage-v2.0.0.md) · [通信发布](releases/stage-v2-communication-v1.0.0.md)

## 从工单追到实际运行

| 实跑样本 | 工单、覆盖入口和生效证据 |
| --- | --- |
| 原导航验收 `base26-v2/h02`（宽门房间，A0） | `local-runs/base26-v2/ready/h02.json` 和 `scenes/h02.json` 绑定世界、初始位姿、种子和原环境。批次 `shim/python3` 将常规 HQ 启动替换为工单的 `local-runs/base26/bootstrap.py`，仓库保留 [plain_bootstrap.py](../net01/navigation_stage/plain_bootstrap.py) 作为发布副本。实际 argv 见 `h02/base26-hq-bootstrap.json`，源码与适配见 `h02/controller/allocation-events.jsonl` 和 `post-exit/h02/{acceptance-witness,coordination-selector-witness,proof}.json`。 |
| 已发布通信 A0 简单规则 `stage-v2-transport-five/f01`（同图，另一五种子批次） | [batch.py](../tools/stage-v2-communication/stage-v2-transport-five/batch.py) → `ready/f01.json` → [shim/python3](../tools/stage-v2-communication/stage-v2-transport-five/shim/python3) → [four_transport_plain_bootstrap.py](../net01/navigation_stage/four_transport_plain_bootstrap.py)。`f01/base26-hq-bootstrap.json` 记录真实 argv，`post-exit/f01/runtime-witness.json` 记录 23 次策略调用、0 次 NN 输出、701 维留存编码、两模块启动事件、三车 SLAM 进程参数路径，以及共享图实收和路线检查。 |
| 上述两样本的 ROS/Gazebo 入口 | [run_network_case.popen()](../net01/run_network_case.py#L603) 识别冻结启动入口，按配置选择 footprint critic 启动链；批次 `shim/ros2` 最终选 [continuous_slam_launch.py](../net01/navigation_stage/continuous_slam_launch.py)（原 A0）或 [four_transport_slam_launch.py](../net01/navigation_stage/four_transport_slam_launch.py)（四路批次）。后者复用前者的 SLAM 改写逻辑。每轮 `continuous-slam-revision.json`、`peer_nav2_tb{1,2,3}.yaml`、`slam_tb{1,2,3}.yaml`、`effective_contact_robot.sdf` 与 `launch.log` 是生成后证据。 |
| 公共 HQ 组装 | wrappers 先向 `Allocator` 安装同拍路线逻辑，再包裹 `shared_navigation_map.install_hq()`，调用 [exploration_controller_bootstrap.py](../net01/exploration_controller_bootstrap.py) → [consumer_controller_bootstrap.py](../net01/consumer_controller_bootstrap.py)。`GZHeadquarters` 调用 `RL04Headquarters`、`CheckpointHeadquarters` 和 `HeadquartersControl` 的公共状态与派发逻辑。原工单命令行沿用 `--arm rl` 与 checkpoint 参数，实际策略由注入后 [ObservedGainRatePolicy](../net01/room_coordination/plain_selector.py) 和调用记录区分。 |

两份 READY 的 `source_commit`、`runtime_base_source_commit` 均为 `a1df96ac7fea05a1ed3bddaf285a234c7f7f79c0`，并保留 `source_binding_relative_repo=local-runs/q418/COMMON_BINDING.json`、冻结源路径及独立适配模块的绑定。该 SHA 标识底层冻结源；审计 SHA 标识当前仓库快照。发布资料同时列出工单、源代码副本和本机运行依赖。后续工单应记录基座和新增模块两套绑定，重新核实生效节点与参数。仅执行 README 普通示例或直接启动通用脚本会走不同的默认配置。[冻结配置](releases/navigation-stage-v2.0.0/NAVIGATION_PROFILE.json) · [运行交接](../tools/stage-v2-communication/README.md) · [本机安装与归档](LOCAL_ENVIRONMENT.md)

| 已生效配置 | 值与证据 |
| --- | --- |
| 模型和时钟 | ROS 2 Humble、Gazebo Classic、三台 TurtleBot3 Waffle、A0 业务在 ROS 域 92 内经 DDS 直连。原工单使用 10 ms 物理控制量子、40 ms 绝对墙钟节拍，预热至 G20，在 G25–135 每 5 仿真秒分配，G140 结束 120 仿真秒窗口。 |
| 底盘、雷达与定位 | `h02/effective_contact_robot.sdf` 中以 30 Hz 驱动插件 `libbase01_diff_drive.so` 接收 `cmd_vel`、发布轮式 `odom` 及 TF，5 Hz 雷达发布 `scan`，量程 0.12–10 m。模型含 IMU 与独立底盘接触传感器。三车各用 `multirobot_slam_toolbox_node`、分辨率 0.05 m、`use_scan_matching: true`、`do_loop_closing: false`。 |
| Nav2 配置 | `h02/peer_nav2_tb1.yaml` 中 `GridBased = nav2_smac_planner/SmacPlanner2D`、`allow_unknown: true`、规划容差 0.5 m。`FollowPath = dwb_core::DWBLocalPlanner`，20 Hz，`max_vel_x: 0.26` m/s。局部/全局 costmap 分辨率 0.05 m、`robot_radius: 0.25` m、膨胀半径 0.55 m，启用 footprint critic 和邻机 keepout 后膨胀。任务到达 XY 和 yaw 容差分别是 0.25 m 和 0.25 rad。 |
| 上层候选、选点和协调 | `rl04_approach_v2`、`peer-compact-v1`、`maximum-participation-v1`、`room-observed-gain-rate-v1`、`room-counterflow-v1`。每车候选数上限 5，联合作用 17 槽；活动路线门看 0.442 m 前缀，同拍派发门共享图启用后看 1.5 m 前缀，二者在对应作用域使用 0.55 m 路线距离阈值。 |
| 版本化导航保护 | `a0-shared-navigation-active-route-v3`、`a0-approved-shared-seed-route-v1`、`smac2d-floor-planner-v4`、`dwb-padded-footprint-obstacle-prevention-v1`、`peer-body-postfilter-inflation-v3`、`followpath-context-backup-v2`、`owned-goal-source-odom-progress-v1`。配置见 READY 的 `network` 与各轮生效 YAML/启动日志。 |

[仿真与传感器启动](../workspace/gz01/scene_launch.py#L146) · [Nav2 碰撞评估器适配](../net01/nav2_footprint_critic_launch.py) · [恢复行为树](../net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml) · [本机运行绑定](LOCAL_ENVIRONMENT.md) · [L5 源码审计](EXP01_L5_AUDIT.md) · [L6 与 C0 源码审计](EXP01_L6_C0_AUDIT.md)

## 分层架构

```mermaid
flowchart TB
    subgraph G["Gazebo / ROS 2 机器人侧 ×3"]
        L1["L1 雷达、轮式里程计、底盘驱动"]
        L3["L3 各机 SLAM Toolbox 与 TF"]
        L2["L2 Nav2 BT、SmacPlanner2D、DWB、Costmap"]
        Peer["邻机 KeepoutFilter 与膨胀"]
        Truth["Gazebo ModelStates、底盘 contact"]
    end
    subgraph HQ["中央与地图节点 · A0 业务 ROS DDS 域 92"]
        L4["L4 地图投影/融合、状态时效与位姿对齐"]
        NavMap["本机图起步、带 epoch 的各机共享导航图"]
        L5["L5 Frontier、观测点、可达路费与收益代理"]
        L6["L6 联合动作掩码、确定性联合收益率、目标承诺"]
        L25["L2.5 活动路线过滤与同拍路线冲突"]
        Guards["UUID 目标保护与里程进展门"]
    end
    subgraph EV["独立实验监督与离线评价"]
        Obs["原始记录、参考自由空间、覆盖/轨迹/接触评价"]
        Stop["独立停止链 · 取消、零速、暂停"]
    end
    L1 -->|scan、odom、TF| L3
    L1 -->|scan、odom| L2
    L3 -->|各机 OccupancyGrid 和 TF| L4
    L1 -->|odom| L4
    L4 -->|中央图、位姿、各机导航栅格| L5
    L4 --> NavMap
    NavMap -->|各机 static layer| L2
    NavMap --> L5
    L4 -->|邻机位置| Peer
    Peer --> L2
    Peer -->|geometry / freshness| L5
    L2 -->|实际 plan| L25
    L25 -->|候选筛选| L5
    L25 -->|candidate_conflicts| L6
    L5 -->|候选及代价| L6
    L6 -->|NavigateToPose pose| L2
    L2 -->|cmd_vel| L1
    L2 -->|UUID、反馈、终态| Guards
    L4 -->|odom / TF| Guards
    Guards -->|目标清理、首成功触发| L6
    Guards -->|激活事件| NavMap
    Truth --> Obs
    L4 --> Obs
    L2 --> Obs
    Obs --> Stop
    Stop -->|保护与收尾| L2
    Stop -->|清零| L1
```

| 功能层 | 当前模块、数据接口和职责 |
| --- | --- |
| L1 | [scene_launch.py](../workspace/gz01/scene_launch.py#L194) 生成带监测的模型并命名空间隔离设备；设备侧 `/<r>/scan`、`/<r>/odom`、TF、`/<r>/cmd_vel`。接触消息送独立观察器。 |
| L2 | [nav2_smac_launch.py](../net01/nav2_smac_launch.py)、[nav2_footprint_critic_launch.py](../net01/nav2_footprint_critic_launch.py)、[恢复 BT](../net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml)。现有 BT 约 1 Hz 请求 `ComputePathToPose`，以 `FollowPath` 执行，具局部/全局清图、Spin、Wait、BackUp。 |
| L2.5 | [active_route_guard.py](../net01/active_route_guard.py)、[route_admission.py](../net01/room_coordination/route_admission.py)、[peer_keepout.py](../workspace/gz01/peer_keepout.py)、[nav2_peer_geometry_launch.py](../net01/nav2_peer_geometry_launch.py)。分别负责活动路线过滤、同拍冲突、物理占位/净空与 costmap 接线。实际 `/<r>/plan` 的 Path 为无 UUID 话题，HQ 使用所有权、接收和几何证据关联。 |
| L3 | [scene_launch.py](../workspace/gz01/scene_launch.py#L319)、[continuous_slam_launch.py](../net01/navigation_stage/continuous_slam_launch.py#L24)。SLAM 跟踪 `map → odom`，与 `odom → base` 共同支持每车姿态。其局部网格 `/<r>/map` 是 L4 输入；中央融合地图从业务订阅获得。 |
| L4 | [merge_map.py](../workspace/src/merge_map/merge_map/merge_map.py#L7) 按工单 `common←local` 标定平移和 yaw 逆投影到公共网格，融合取栅格最大值、占用优先，头部时间取最老输入。 [control.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/control.py#L77) 用 `/merge_map` 更新地图，用 `odom` 源时间查实际 TF 更新机器人姿态；`bound_peer` 调用邻机状态与掩码链。 |
| L5 | [Allocator.get_observation()](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)、[frontier.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/frontier.py)、[observations.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/observations.py)。输出带地图版本的决策快照、按车候选和过滤结果。 |
| L6 | [select_joint()/joint_utility()](../net01/room_coordination/plain_selector.py)、[slot_mask()/JointAction](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py)、[GZHeadquarters.allocate_common()](../workspace/gz01/headquarters.py#L176)。从共同合法组合挑选，`Allocator.apply()` 提交 token，公共执行链按机器人发送。 |
| 监督 | [Observer](../workspace/gz01/run_case.py) 订阅真值/接触并负责安全检查和停止；[三视图离线评价](../tools/analyze_t95_views.py) 和 [metrics.py](../workspace/gz01/metrics.py) 用独立世界参考度量。正常 HQ 的输入为机器人观测、标定、实际消息和 action 数据。 |

## 一轮自主探索及共享图切换

```mermaid
sequenceDiagram
    participant G as Gazebo 底盘与雷达 ×3
    participant S as SLAM 与 TF ×3
    participant M as 地图融合与共享图 relay
    participant H as GZHeadquarters / Allocator
    participant N as Nav2 ×3
    participant O as 源证据与独立观察器
    G->>S: scan、轮式 odom/TF
    G->>H: odom，按源时间使用已收到的 TF
    S->>M: 各机 OccupancyGrid
    S-->>H: 各机地图与 TF
    M->>H: merge_map 观测
    M->>N: 起步阶段本机 SLAM 导航图
    loop G25 至 G135 的 5 仿真秒决策槽
        H->>H: tick、地图版本与位姿/新鲜度检查
        H->>H: Frontier 生成，路费/可达性，L2.5 检查
        H->>H: 联合掩码、收益率选点、apply 提交 token
        opt 有新目标
            H->>N: 锁外派发，转换到各机 map，NavigateToPose
            N-->>H: 接受/拒绝、目标 UUID
        end
        opt 已接受且在执行目标
            N->>N: ComputePathToPose，周期重规划
            N-->>H: 实际 plan，按请求和状态关联活动目标
            N->>G: FollowPath 控制与恢复产生 cmd_vel
            N-->>H: 带所有权的 action feedback
            G->>S: 移动后的 scan、odom 与 TF
            S->>M: 更新各机 SLAM 图
            M-->>H: 新的中央融合图
        end
        opt 活动目标结束
            N-->>H: 带所有权的 action result，提交实际终态
        end
        opt 三机均有首个带 UUID 的成功
            H->>M: shared_navigation/activate，携带仿真 epoch
            M->>N: 各机 frame 的融合导航图，relay 切换
            M-->>H: 三机 link_map 匹配激活 epoch
            H->>H: 激活共享栅格与活动路线检查
        end
        G-->>O: ModelStates、contacts，仅监督/评价
        M-->>O: 中央网格，按实际接收时刻度量
    end
    O->>N: 终止时精确 UUID 取消
    O->>G: 零速、暂停与收尾确认
```

四路执行配置的 A0 仍走本域 DDS。它保留同一套 relay 和 `/<r>/shared_navigation/link_map` 接口；relay 启动时用 `/<r>/map`，随后将带激活标记的融合结果交给 Nav2 的 `/<r>/shared_navigation/map`。中央只有收到三个匹配标记的网格才切换候选规划输入；融合下行要求三份最新栅格年龄均在 0–4 仿真秒。实跑 `h02` 在 G25.41 发请求、G25.44 启用，`f01` 在 G25.39 发请求、G25.42 启用。若某车一直未完成首目标，会继续处于本机导航阶段。这是 EXP-02 集中出发与狭窄图要区分的一种机制状态。[共享图安装与触发](../net01/shared_navigation_map.py#L139) · [融合发布](../net01/shared_navigation_map.py#L254) · [四路实际运输合同](../net01/navigation_stage/four_transport_contract.py)

## 已发布性能的可用范围

- 原导航 A0 简单规则在三图每图 4 种子，12/12 中央质量有效 T95，范围 37.99–90.51 仿真秒。同种子固定 PPO 11/12。阶段导航 v2 宽门宽通道和分散起点适合作历史锚点。 [导航定版数据](../results/navigation-stage-v2/README.md)
- 宽门房间四路配对每组 5 种子，两个选点各 20/20；A0 简单规则 45.09 s、PPO 54.17 s。另有 4 个先导合格窗口和 1 次自主前 A0 启动失败。策略顺序成批执行，单图结果用于交接。 [发布表及逐轮距离](../results/navigation-stage-v2-communication/README.md)
- 五图简单规则复验 10/15，最难布局之一交替挡墙 0/3；旧困难图、较窄房间与后续宽门场景分开引用。路径门触发、覆盖达标、碰撞或持续等待都需各自的证据。 [五图逐轮证据](../results/plain-selector-multimap/README.md) · [困难地图及异常复盘](EXP01_EVIDENCE_MAPS.md)
