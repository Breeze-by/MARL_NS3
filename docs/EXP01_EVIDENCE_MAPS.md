# EXP-01｜失效证据、地图资产与场景建议

审计日期 2026-12-10。当前 `main` 为 `8ff11ea370ea13cb646ef435697d38584fdeef5b`。本文读取封存数据、实际启动工单、SDF 和配置，复算部分观测量。历史工单保留各自的源码绑定和实测结局。路径含 `local-runs/` 的链接指向工作站上的保留资料，Git 克隆可从发布清单和结果索引追溯这些资料。 [阶段导航 v2 发布](releases/navigation-stage-v2.0.0.md) · [通信发布](releases/stage-v2-communication-v1.0.0.md) · [运行环境](LOCAL_ENVIRONMENT.md) · [归档与恢复](../archive/README.md)

当前发布锚点为 `base26-v2`、`room-observed-gain-rate-v1`、`room-counterflow-v1`。三图独立 A0 验收为 12/12 达中央 T95，37.99–90.51 仿真秒。各图固定一组位姿，房间和挡墙为扩大开口后的几何。另一个宽门房间通信批次的简单规则与固定 PPO 均 20/20 达标。下文历史窄图、修订变体和集中起步证据按各自运行条件解释。 [三图冻结结果](../results/navigation-stage-v2/README.md) · [四路通信定版结果](../results/navigation-stage-v2-communication/README.md)

## 1. 轮次消歧与证据口径

| 唯一工单 | 实际条件 | 自主窗及 T95 | 对应证据 |
| --- | --- | --- | --- |
| `nr23f/f07` | Rooms6101 原房间，ROS 直连 A0，固定 PPO，V4 加 `room-seed-route-v2` 起点与候选试验配置 | G20–140，三视图均未达。中央末覆盖 84.66% | [READY](../local-runs/nr23f/ready/f07.json) · [试验变体绑定](../local-runs/nr23f/post-exit/f07/navigation-variant-witness.json) · [三视图](../local-runs/nr23f/post-exit/f07/T95/result.json) |
| `nr23f/f08` | 同图同种子，A0，V4 固定 PPO 对照 | G20–140，三视图均未达。中央末覆盖 35.68% | [READY](../local-runs/nr23f/ready/f08.json) · [连接与覆盖](../local-runs/nr23f/post-exit/f08/connectivity-summary.json) · [三视图](../local-runs/nr23f/post-exit/f08/T95/result.json) |
| `rc24/r01` | 同图同种子，A0，重新执行 V4 固定 PPO 对照。来源工单为 `nr23f/f08`，走出了 `f07` 的起步失效模式 | G20–140，三视图均未达。中央末覆盖 90.57% | [READY](../local-runs/rc24/ready/r01.json) · [匹配结果](../local-runs/rc24/MATCHED_OUTCOMES.json) · [三视图](../local-runs/rc24/post-exit/r01/T95/result.json) |
| 阶段 v2 通信 `f07`、`f08` | `stage-v2-transport-five` 与 `stage-v2-transport-ppo` 是两套同名工单。宽门分散起步房间，分别为 A0、B，物理种子 492977375 | 四轮均合格并达 T95。简单规则 45.48 / 49.20 秒，固定 PPO 51.58 / 51.46 秒 | [发布逐轮索引](../results/navigation-stage-v2-communication/provenance.md) |

三宗历史工单的 READY 指向同一 `rp22/scenes/r07.json` 和房间世界，物理种子 156453264，原生种子 1794020231，RngRun 1，运行时 BASE 源提交 `a1df96ac7fea05a1ed3bddaf285a234c7f7f79c0`。报告中的 G 为原 Gazebo 时钟。G25–135 每 5 秒一槽，共 23 槽。覆盖取预算内质量有效样本，用自主开始时刻计算 T95。工单结局、质量是否通过、中央覆盖、目标终态和实际安全停止分别追溯。 [三份工单](../local-runs/nr23f/ready/f08.json) · [r01 工单](../local-runs/rc24/ready/r01.json) · [原场景](../local-runs/rp22/scenes/r07.json) · [质量规则](../workspace/gz01/metrics.py) · [三视图评价入口](../tools/analyze_t95_views.py)

本文按能支持的结论标记证据强度。**直接观测**使用原始目标 UUID/终态、Nav2 反馈、真值轨迹、接触观察器事件和收到的地图。**机制复算**使用原始决策快照、实际收到的代价图、邻机栅格和路径，经离线重建判定。**反事实或待证**用于未执行的替代目标、移动、让行或回环匹配假设。规划路径赋予目标的归属按接收时间、坐标系、终点和活动路线快照交叉核对。原始 `nav_msgs/Path` 缺少目标 UUID，不能单凭路径顺序建立归属。 [f07/f08 复盘](../local-runs/rc24/f07_f08_coordination.md) · [起步复算及输入](../local-runs/rc24/startup_diagnosis.md)

## 2. 失效证据链

### 2.1 f08｜同拍派出的两条活动路线交会，继发长期互阻

1. G35.72 共享导航地图启用。G40 三台车均空闲，`tb1` 和 `tb3` 获派 `(0.125,-3.275)` 与 `(-4.575,0.575)`。这一拍只有五个终点冲突对，旧首拍路径检查已过，既有活动路线路径快照为空。两车约 G40.74 接受 token 2，各自随后上报的首条合格 Nav2 路径在 `(-3.198,-2.777)` 附近相交，路线局部切向约 1° 与 103°。这是路口交会线索。 [G40 分配原日志](../local-runs/nr23f/f08/controller/allocation-events.jsonl) · [原包路径](../local-runs/nr23f/f08/bag) · [路径对照和归属](../local-runs/rc24/f07_f08_coordination.md)
2. G45 活动路线检查已识别两条在途路线，可过滤其他新候选，现有两个目标继续执行。Gazebo 同拍位置给出两车 G45 相距 0.633 m，G50 约 0.563 m。G50 起中央两车出现 `peer_guard_at_seed`，局部代价值分别为 93、87。Nav2 目标于 G61.31、G61.35 实际中止（状态 6），之后从 G65 至 G135 连续 15 槽两车均无合法候选。自主窗内真值最小中心距 0.56124 m，终点样本 G140。全轮三个实际成功目标和两次 Nav2 中止，三车累计实走 1.88、5.96、1.17 m。中央与本地图并集末覆盖分别 35.68% 和 35.76%。证据支持路线交会后持续互阻，起点代价和恢复日志允许进一步拆解最先触发的局部控制因素。 [真值轨迹](../local-runs/nr23f/f08/trajectories.csv) · [导航日志](../local-runs/nr23f/f08/launch.log) · [目标、取消和路程](../local-runs/nr23f/post-exit/f08/stalls.json) · [三视图](../local-runs/nr23f/post-exit/f08/T95/result.json)
3. 归档 G40 输入复算发现原所选两候选的**栅格路线**前 0.442 m 最小间距 1.353 m，前 1.50 m 为 0.170 m。实际安装的 `room-counterflow-v1` 回放在相同 701 维观测下新增六个冲突对，动作由 `[1,WAIT,7]` 变成 `[1,WAIT,9]`，仍发两个任务。G45 只有一台空闲，掩码和动作保持原样。这个结果覆盖原快照中的静态路线前缀和决策变化，后续通行效果缺少该反事实的实跑证据。 [离线回放](../local-runs/rc24/f08_route_replay.json) · [安装后复算](../local-runs/rc24/f08_route_installed.jsonl) · [协调源码](../net01/room_coordination/route_admission.py)

### 2.2 f07、r01｜首目标取消，起点屏蔽与局部前沿缺失形成起步互锁

- 两轮 G25 均选 `[0,2,4]`。tb2 首目标 `(-3.475,-4.725)`，初始分配栅格路程 0.624 m。原中央守卫要求 20 仿真秒平移 0.50 m，两个进展锚点实测 0.377 / 0.393 m，Nav2 实际在 G45.71 / G45.60 回报取消（状态 5）。中央 G50 两轮距目标约 0.252 / 0.233 m，估计位置与 Nav2 终点检查在各自坐标和采样时点判定。tb1、tb3 均完成首目标，三车各成功一次的共享导航门始终未开。f08 的同一 tb2 首目标曾于 G31.22 成功，因此同一首组合在不同实际执行中出现分叉。 [f07 守卫](../local-runs/nr23f/f07/controller/nav-progress-guard.json) · [r01 守卫](../local-runs/rc24/r01/controller/nav-progress-guard.json) · [f08 目标反馈事件](../local-runs/nr23f/f08/events.jsonl) · [原目标与时间对照](../local-runs/rc24/f07_f08_coordination.md)
- 两轮 tb2 都有 18 槽连续空闲零候选（G50–135），tb3 都有 22 槽（G30–135）。G50 回放中，tb2 具有可信起点连接，用于 `tb2` 搜索的已收邻机栅格中，`tb3` 的占用覆盖了 `tb2` 的起点，距离起点格中心约 0.58347 / 0.58301 m，低于 0.58536 m 的栅格绘制范围。tb3 在 G30、50、135 可达分量约 519–548 格。各采样的共享可达前沿均未落进该车已知自由栅格和自身可达分量。tb2 在候选生成前被门控，tb3 在单机五候选限额生效前即为零。三车累计实走约 19.91 / 0.43 / 0.07 m 与 20.00 / 0.44 / 0.07 m。高末覆盖可由一台车完成大部分探索。 [f07 目标与路程](../local-runs/nr23f/post-exit/f07/stalls.json) · [r01 目标与路程](../local-runs/rc24/post-exit/r01/stalls.json) · [掩码与前沿回放](../local-runs/rc24/startup_replay.jsonl)
- 反事实短移 `tb3` 至 `(-3.075,-3.725)`，G50 路径约 0.553 / 0.554 m。回放用已收地图、局部和全局代价限制、原净空和目标容差检查这段路线。只替换其假设位置，tb2 当拍恢复 3 / 2 个候选，G135 恢复 5 / 2 个候选。另一个原 G25 允许的组合 `[0,3,4]` 会把 tb2 首目标换成长约 0.971 m 的路径。这些都是机制定位或 EXP-02 对照，原两轮没有执行这两个替代动作。 `rc24/r02` 开启同拍协调仍复现起步互锁，启用条件未满足。同种子 `r03` 的短名单内简单规则实际达 T95 99.32 秒，作为对照工单保留，单种子不足以归纳选择器胜负。 [短移反事实](../local-runs/rc24/startup_diagnosis.md) · [r01–r03 动作与结果](../local-runs/rc24/MATCHED_OUTCOMES.json)

### 2.3 后续困难案例和诊断批次

| 已有归档 | 观察到的过程与归类 | 依据 |
| --- | --- | --- |
| `ps25/p06` 原房间，简单规则 | 首拍只有一组合法动作。tb2 G45.53 进展取消，融合导航未启用，tb2/tb3 分别连续 18/22 槽零候选。实际成功目标 5/6 来自 tb1。中央 91.04%。自主窗最小中心距 0.57582 m。复现同类起步模式，当前对比条件下无法仅靠替换 L6 改写这次唯一的首拍选择。 | [实际掩码及选择](../local-runs/ps25/post-exit/p06/coordination-selector-witness.json) · [目标终态](../local-runs/ps25/post-exit/p06/stalls.json) · [轨迹](../local-runs/ps25/p06/trajectories.csv) |
| `ps25/p09` OpenRing，简单规则和同拍协调 | tb3 在 G30、tb2 在 G35 分别接目标，tb2 起步前缀到已接收活动路线 0.782 m，通过 0.55 m 限制。两车随后报告无有效局部轨迹，G53.25 / 53.29 实际中止，各有 17 个连续槽无合法候选。真值两车 G40 已约 0.574 m，末前最小 0.57367 m，中央末覆盖 85.57%。这是跨拍的相互阻塞线索，方向证据不足以判定为狭廊对向争抢。 | [分配及活动路线](../local-runs/ps25/p09/controller/allocation-events.jsonl) · [目标与等待](../local-runs/ps25/post-exit/p09/stalls.json) · [轨迹](../local-runs/ps25/p09/trajectories.csv) |
| `ps25/p05,p10,p15` 窄版挡墙，简单规则和同拍协调 | 三轮未达，中央 65.90% / 59.41% / 65.98%，最东 7,965 个自由评价格均未知。p05/p10 首段集中占用第一道挡墙北口，G35 所有合法组合都让西侧两车过该口。p05 首条真实路径 15.80 / 13.70 m，短前缀仍相距 2.27 m。tb2 最先停滞时 tb1 约相距 3.7 m，之后才出现共路阻塞。p10 的 G95/100/105 有 5/5/3 项 tb1 候选被原活动路线守卫过滤，路线净距约 0.420 m。p05 23 槽均无最东段合法目标及相关前沿。较早进东中段的合法备选确实存在，实际未选。证据支持长绕路、执行停滞、共享路线和前沿可见范围共同限制进展。起步过关、地图质量合格及最东候选缺失需分别记录。 | [p05/p10 原始重建与轨迹图](../local-runs/ps25/zigzag_diagnosis.md) · [p15 逐槽与末图](../local-runs/ps25/zigzag_p15.json) |
| `navmaps19`、`navmaps20` 交叉走廊与错位房间 | 交叉走廊 19 批三变体均达，20 批一对 81.59 / 89.15 秒。错位房间 19 批 base/native 末覆盖 68.74% / 56.11%，wall 为 119.18 秒达标且有 25 次原始规划失败。20 批两轮 87.52% / 87.48% 均未达，原始全局规划失败 8 / 12 次。候选、墙距和额外预览随变体变化。计数支持规划困难，逐次失败的障碍来源及相互等待链仍缺证。 | [19 原批次](../local-runs/navmaps19/BATCH_SUMMARY.json) · [20 原批次](../local-runs/navmaps20/BATCH_SUMMARY.json) |
| `navmaps21`、`navmaps22` | 21 批增加了 `CenterClearance`。单轮挡墙和柱廊末覆盖 59.72% / 86.48%，T 形走廊以 101.41 秒达标。22 批挡墙 `p10/p11` 末覆盖 61.08% / 62.76%，各有 2/3 次进展取消和 0 次 DWB 无有效轨迹，试验版有三槽改变选点。柱廊 `p20/p21` T95 为 87.63 / 49.16 秒，原始 GridBased 失败 12 / 24 次，DWB 无有效轨迹 7 / 1 次。p20 七次 DWB 见证均为 tb3，以滤镜后致命栅格命中为主，原始层致命命中为零。轮数和预览口径限制推广。 | [21 原批次](../local-runs/navmaps21/BATCH_SUMMARY.json) · [22 p10](../local-runs/navmaps22/p10/SUMMARY.json) · [p11](../local-runs/navmaps22/p11/SUMMARY.json) · [p20](../local-runs/navmaps22/p20/SUMMARY.json) · [p21](../local-runs/navmaps22/p21/SUMMARY.json) · [见证源码](../local-runs/ncx19/diag/witness.cpp) |
| `base26/v02 → base26-v2/z01` 宽版挡墙 | v02 的 tb3 在 G117.5 附近，对同一个里程计点的 `map→odom` 投影跳变 2.480 m，物理相邻样本只移 0.0247 m，触发 1 m 定位保护。曾观测到 T95 75.55 秒，工程窗口提前停止。v2 关闭自动回环的同种子 z01 在 75.23 秒达标并完整停止。定位跳变和保护直接可证，假回环的匹配候选和分数缺失。 | [原 TF、位姿、保护复算](../local-runs/base26/v02-localization-evidence.json) · [修订后验收](../local-runs/base26-v2/post-exit/z01/acceptance-witness.json) · [实际配置入口](../net01/navigation_stage/continuous_slam_launch.py) |

**证据分类。** f08 与 p09 支持持续近距互阻及原预算内未解除。f07、r01 与 p06 支持起步互锁，阻塞链包括生命周期门和缺有效候选。旧系统没有逐动作等待依赖图，物理约束下“无任何进展动作”的死锁证明仍待补。连续目标取消或 DWB 搜索失败不足以确认活锁，后者需要重复退避、重派或换向及持续无净进展的联合证据。已有通道共用记录多为同向或交会，对向单车道和三车等待环需专项场景。定位失效已有明确单例。地图物理无解与观测、规划或调度受限仍需按起点、目标和执行模型逐案判断。 [原房间三种机制](../results/rooms-direct-navigation/README.md) · [五图失败轨迹](../results/plain-selector-multimap/README.md) · [导航失败原批次](../results/navigation-diagnostics/README.md)

## 3. 接触观察器能力与独立评价

原 Gazebo 机器人 SDF 有 10 Hz `baseline_contacts`，`libgazebo_ros_bumper.so` 将 `base_collision` 的接触映射为各车 `contacts`。实际主车身碰撞长宽 0.265 × 0.265 m，且相对车体参考点有 -0.064 m 的 x 偏移。轮、万向轮、雷达另有碰撞体。观察器以传感 QoS 订阅，收到非空状态才写 `kind=contact`、两个碰撞体名并记安全危险。模型状态观察器独立检查最小中心距，低于 0.30 m 会标危险；该值、0.55 m 路线净空与物理接触是三种量。 [历史实际模型](../local-runs/nr23f/f08/effective_contact_robot.sdf) · [订阅与事件源码](../workspace/gz01/run_case.py#L293) · [bumper ROS 2 实现](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_bumper.cpp)

| 工单 | 自主窗 Gazebo 同拍最小中心距 | 全观察期每车 contacts 收报数 | 原事件与安全记录 |
| --- | ---: | ---: | --- |
| `nr23f/f07` | 0.57730 m，tb2–tb3，G42.7 | 1437 / 1437 / 1437 | 0 个接触事件，hazard 为空。[轨迹](../local-runs/nr23f/f07/trajectories.csv) · [事件](../local-runs/nr23f/f07/events.jsonl) · [结果](../local-runs/nr23f/f07/result.json) |
| `nr23f/f08` | 0.56124 m，tb1–tb3，G140.0 | 1435 / 1435 / 1435 | 0 个接触事件，hazard 为空。含停止观察的全程最小 0.56115 m。[轨迹](../local-runs/nr23f/f08/trajectories.csv) · [事件](../local-runs/nr23f/f08/events.jsonl) · [结果](../local-runs/nr23f/f08/result.json) |
| `rc24/r01` | 0.57157 m，tb2–tb3，G27.7 | 1440 / 1440 / 1440 | 0 个接触事件，hazard 为空。[轨迹](../local-runs/rc24/r01/trajectories.csv) · [事件](../local-runs/rc24/r01/events.jsonl) · [结果](../local-runs/rc24/r01/result.json) |
| `ps25/p09` | 0.57367 m，tb2–tb3，G139.9 | 1434 / 1434 / 1434 | 0 个接触事件，hazard 为空。[轨迹](../local-runs/ps25/p09/trajectories.csv) · [事件](../local-runs/ps25/p09/events.jsonl) · [结果](../local-runs/ps25/p09/result.json) |

以 `trajectories.csv` 的 `sim_s` 分组，取有三台机器人同时采样的 G20–140 区间，逐组三对中心求距。以上各轮有 1201 个三车齐备的 0.1 s 仿真时刻。全轮 contacts 收报计数含自主窗外，确认话题有数据，不包含接触事件持续时长。所查四轮 SQLite 各分包的 topic 表有 `/gazebo/model_states`、三机 `/plan`，未包含 `contacts`，与录包源码一致。零事件只说明存档观察器没有记录到受监测车身接触。未保留接触原包、所有 link 的接触、阳性对照及丢包或采样漏检校准。100 ms 一次的离散轨迹也只能提供样本最小值。DWB 的 `COLLISION_WITNESS` 记录规划采样中的致命或未知代价格，应统计为规划证据。 [原录包话题](../workspace/gz01/run_case.py#L688) · [见证源码](../local-runs/ncx19/diag/witness.cpp)

EXP-02 建议以只读监督端订阅 Gazebo 物理引擎的接触流及原 `contacts`，记录实际 Gazebo 时间、碰撞体名、机器人及障碍身份、必要时接触深度/力。使用已知接触阳性、保证分离阴性和一个短接触采样用例估计漏检。归并同一对碰撞体的连续接触并去重双车上报，区分车-车、车-墙、预期地面接触，单列原始样本与事件数。独立录 `model_states` 的时间、XY、yaw、速度，按车体姿态计算足迹间距；保留中心距供与历史对比。取真值只限评价与独立监督，正常规划使用收到的地图、位姿和业务反馈。时间重叠的扫掠足迹可用于冲突判定，需保留采样频率、同步容差及缺测。连续时间 MAPF 的原论文也把运动模型和冲突检测精度列为成立条件，其等速图边运动与当前底盘闭环有差异。 [现有记录入口](../workspace/gz01/run_case.py#L293) · [Andreychuk 等，IJCAI 2019，§2–4](https://www.ijcai.org/proceedings/2019/0006.pdf)

专项事件定义应在开发用例先冻结。路径相交记作空间候选冲突，同时占用相同资源或扫掠足迹才记作时空冲突。近距事件使用独立预登记的净空阈值与连续时段，报告次数、最小距离和总时长。等待应记录 `blocked_by`、资源、任务 UUID、时间与运动进展。死锁用持续超过预登记无进展阈值的等待依赖环判定。无法验明等待环的长期互阻单列，日志覆盖到解除或预算结束；活锁用重复换向、让行或重规划而有效进展未达最低门槛的周期证据。区分主动预约等待、安全停止、实际中止、预算取消、规划无解和超时。历史旧日志保留“过程未知”分类。 [原守卫状态](../net01/nav_progress_guard.py) · [活动路线检查](../net01/active_route_guard.py) · [真值与地图质量评价](../workspace/gz01/metrics.py)

## 4. 研究地图资产及起点

表中面积为每个场景已有的真值**评价自由区**，不是 SDF 围合建筑面积。最小墙距使用各场景原参考投影或既有静态核对，数字取近似。脚本从实际 SDF 碰撞几何投影 0.05 m 栅格，选出生点连通的任务区，再检查评价边界没有泄漏。三车起点按 tb1、tb2、tb3 排列，下面已登记的组均为 yaw 0 rad。圆周方向、近距和随机合法位姿尚需新的场景冻结。 [评价代码](../workspace/gz01/metrics.py) · [六图连通与共用起点复核](../local-runs/ps25/fixture_audit.md)

| 资产与用途 | 面积 m²、通行几何 | 已用起点 (x,y) m；最小车距 / 墙距 m | 资产依据 |
| --- | --- | --- | --- |
| Rooms6101-Wide-v1，发布锚点、简 | 105.6500。九房间，12 个 2.05 m 门洞 | (-3.450,-3.850) / (-3.900,3.875) / (5.400,-3.550)；7.738 / 1.215 | [跟踪场景](../inputs/scenes/navigation-stage-v1/rooms6101-wide-v1.json) · [实际 h02](../local-runs/base26-v2/ready/h02.json) · [门洞几何](../local-runs/base26/fixtures/rooms6101-wide-v1/geometry.json) |
| Zigzag-Baffle-Wide-v1，发布锚点、中 | 100.1125。四道挡墙和旁通，五个开口 2.30–2.60 m | (-4.550,0.850) / (0.425,-0.725) / (5.775,-2.100)；5.218 / 0.915 | [跟踪场景](../inputs/scenes/navigation-stage-v1/zigzag-baffle-wide-v1.json) · [实际 h01](../local-runs/base26-v2/ready/h01.json) · [几何](../local-runs/base26/fixtures/zigzag-baffle-wide-v1/geometry.json) |
| Pillar-pocket-gallery，柱廊、简至中 | 96.8950。立柱遮挡视线，四个主侧龛开口 2.90–3.925 m，多条绕行路线 | (-4.725,-0.750) / (-3.725,1.650) / (-0.125,-1.650)；2.600 / 0.605 | [跟踪场景及复制绑定](../inputs/scenes/navigation-stage-v1/pillar-pocket-gallery.json) · [实际 h03 场景](../local-runs/base26-v2/scenes/h03.json) · [原几何](../local-runs/navmaps21/maps/pillar-pocket-gallery/geometry.json) |
| Rooms6101，原九房间、中至难 | 100.1900。12 个 1.40 m 门洞。紧凑同房间起步 | (-3.424,-3.582) / (-3.799,-4.232) / (-3.049,-4.232)；0.750 / 1.165 | [跟踪世界](../inputs/worlds/eval-rooms-common-6101.sdf) · [实际 PS25 场景](../local-runs/ps25/scenes/p01.json) · [原门洞](../local-runs/base26/fixtures/generate.py) |
| Corr6201，短支廊与梳状分支、中 | 38.8950。主轴宽 1.80 m，侧臂净宽约 1.47–1.60 m，死端多 | (0.725,-0.150) / (0.350,-0.800) / (1.100,-0.800)；0.750 / 0.465 | [碰撞体横截面来源](../inputs/worlds/eval-corridor-common-6201.sdf) · [实际 PS25 场景](../local-runs/ps25/scenes/p03.json) · [布局生成](../workspace/rl02/maps.py#L106) |
| OpenRing6301，环路与替代路、中 | 101.7675。室内隔墙开口 1.40 m，外环可绕行，具备紧凑起步历史 | (-4.292,0.091) / (-4.667,-0.559) / (-3.917,-0.559)；0.750 / 0.915 | [跟踪世界](../inputs/worlds/eval-open-ring-common-6301.sdf) · [实际 PS25 场景](../local-runs/ps25/scenes/p04.json) · [布局生成](../workspace/rl02/maps.py#L96) |
| zigzag-baffle-hall，窄版挡墙、难 | 96.7700。五开口 1.50–1.65 m，交替绕行，第二隔断中部旁通 | (-4.550,-3.750) / (-4.550,-0.400) / (-2.200,3.125)；3.350 / 0.915 | [场景与 SDF](../local-runs/navmaps21/maps/zigzag-baffle-hall/scene.json) · [实际净宽](../local-runs/navmaps21/maps/zigzag-baffle-hall/geometry.json) · [PS25 三次失败](../results/plain-selector-multimap/README.md) |
| branching-t-corridors，T 分岔、中 | 34.0300。主轴 1.75 m，支线 1.25–1.65 m，树状多死端 | (-4.050,0.050) / (-0.800,0.050) / (3.850,0.050)；3.250 / 0.815 | [场景与 SDF](../local-runs/navmaps21/maps/branching-t-corridors/scene.json) · [实际净宽](../local-runs/navmaps21/maps/branching-t-corridors/geometry.json) · [物理资格](../local-runs/navmaps21/p3/SUMMARY.json) |
| cross-corridors，交叉环和死端、中至难 | 29.9775。四路口形成中心环，八死端，四主轴宽 1.25–1.35 m | (-2.125,-1.225) / (-2.625,-1.925) / (-1.775,-1.925)；0.783 / 0.436 | [场景与 SDF](../local-runs/navmaps19/maps/cross-corridors/scene.json) · [实际净宽](../local-runs/navmaps19/maps/cross-corridors/geometry.json) |
| offset-rooms，错位门房办公室代理、难 | 96.2300。五间不规则房接 1.45 m 主走廊，六道门 1.15–1.30 m | (-0.825,-0.125) / (0.025,-0.125) / (0.875,-0.125)；0.850 / 0.665 | [场景与 SDF](../local-runs/navmaps19/maps/offset-rooms/scene.json) · [实际净宽](../local-runs/navmaps19/maps/offset-rooms/geometry.json) |
| dev-hard-corridor / 4202，历史困难调试 | 37.7775。主轴 1.80 m，侧臂约 1.46–1.54 m，历史曾用 600 秒 | (0.725,-2.125) / (0.350,-2.775) / (1.100,-2.775)；0.750 / 0.525 | [跟踪场景与历史暴露](../inputs/scenes/regression-hard-common-4202-dwb-v1.json) · [跟踪世界](../inputs/worlds/dev-hard-corridor.sdf) |

![已发布的两个宽版布局与柱廊，含实际起步几何](../results/navigation-stage-v1/layouts.png)

资产层级如下。Git 中 `inputs/worlds` 的七份 SDF 已覆盖原房间、Corr6201、OpenRing、4202 和三图发布资产。柱廊发布有 Git 副本，`base26-v2/h03` 的本机工单实际指向 navmaps21 原布局，资产盘点计为一张。navmaps19/21 另外保留上表 cross、offset、窄挡墙和 T 分岔的场景、生成器和几何，navmaps20/22 的实验复用这些布局。工作区 `workspace/src/worlds` 和 `workspace/src/multi_robot/worlds` 有 empty/empty_square、旧 Gazebo 经济场景、TB3 world、maze、shapes、world_01 等通用或祖先资产。PGM 和 mask 来自已保存地图及代价图输入，正式探索世界资格需靠 SDF 与场景绑定重新建立。RL02 的 econ A/B、partition、baffles、hub、loop 和 branching 族有历史训练、验证与测试几何，4202 已明确暴露于训练。保留这些资产作开发或历史参考；正式盲测登记需要独立几何。 [地图输入目录](../inputs/worlds/) · [历史 Gazebo 资产](../workspace/src/worlds/) · [多机器人世界](../workspace/src/multi_robot/worlds/) · [PGM 和 keepout 资产](../workspace/src/maps/) · [生成族与训练/验证/测试清单](../workspace/rl02/maps.py#L190) · [旧地图恢复入口](../archive/README.md)

## 5. 通道合格条件与八图计划

### 5.1 用实际加载参数确定通行条件

`base26-v2/h02` 实际 Nav2 配置使用 0.05 m 栅格、`robot_radius=0.25` m、默认足迹 padding 0.01 m、静态和同伴滤镜膨胀半径 0.55 m、缩放 3.0。DWB `ObstacleFootprint`，线速度上限 0.26 m/s、角速度上限 1.0 rad/s，SmacPlanner2D，默认运动执行包括局部重规划、恢复和终点容差。路线净空 0.55 m、邻机栅格半径包含栅格离散补偿、地图膨胀代价和独立物理接触均应单列。使用预算时间时必须把各机器人转向、进展守卫和执行延时纳入。 [实际加载 YAML](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) · [实际足迹绑定](../local-runs/base26-v2/h02/navigation-controller-revision.json) · [冻结工单](../local-runs/base26-v2/ready/h02.json) · [邻机区域](../workspace/gz01/peer_keepout.py)

静态筛选先用物理足迹及其转向扫掠、实际有效 Nav2 足迹和统一的裕度验算。直线上单车与两车并行的**筛选下界**为 $W_1=2r_e$、$W_2=2r_e+d_e$。其中 $r_e=0.26+\delta_w$ m 为含 padding 的等效导航半径与单侧裕度之和，$d_e=\max(2r_e,0.55+\delta_p)$ m 为采用同一净空基准的车间中心距。两项裕度分别覆盖墙边的栅格、定位与控制误差和车间相对位置误差。零额外裕度时下界为 0.52 m 和 1.07 m，供确定量级。0.05 m 栅格半对角约 0.0354 m，若用于投影边界误差，应只在对应计算中计一次。0.55 m 膨胀中存在软代价，直接从净宽扣除两倍膨胀半径会错把部分可行空间归为物理无解。门洞、弯角和侧龛还要审核横向扫掠、可停留车位、撤退区和对车占用期间的活动路径。现有六图 0.25/0.38 m 静态墙距连通支持单车中心可达性，双车通行需单独验证。对单车道须验证整段资源互斥及两端等待点，要求主动退避的图须验证退避动作能走通。 [静态连通复核](../local-runs/ps25/fixture_audit.md) · [本机足迹与膨胀参数](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) · [连续运动冲突模型 §2–4](https://www.ijcai.org/proceedings/2019/0006.pdf)

### 5.2 八张正式对照图的建议名单

六张复用、两张需新建。发布的原场景及历史对照完整留档。另选同一拓扑的新几何作盲泛化，已经看过结果的对照图不计入盲集。难度表示预注册的能力压力和几何结构，不按某种算法既有达标率事后分级。原简单图、原困难图和新增图沿用一套参数资格。 [阶段 v2 三图](../results/navigation-stage-v2/README.md) · [旧五图](../results/plain-selector-multimap/README.md) · [历史几何与评价限制](../local-runs/ps25/fixture_audit.md)

| 图 | 难度、拟用起点 | 主检验与准备工作 |
| --- | --- | --- |
| 1. **Open**，新增低遮挡开放厅与散布障碍 | 简，分散与同侧集结，加入不同 yaw | 建立开放负对照、学习密度变化与重复探索开销。可复用生成器和技术风格，先封闭参考区、选少量确有碰撞几何的障碍，记录可探索面积与障碍密度。 [生成与投影](../workspace/rl02/maps.py#L125) |
| 2. **Rooms6101-Wide-v1** | 简，发布原分散起点为锚点，另登记同房间集中场景 | 验证版本可比性和自主分散。原窄房 `Rooms6101` 主要用于复现 f07/r01/p06、门洞竞争和紧凑起点，作为开发回归或扩展对照。 [发布场景](../inputs/scenes/navigation-stage-v1/rooms6101-wide-v1.json) · [原紧凑场景](../local-runs/rp22/scenes/r07.json) |
| 3. **Office / offset-rooms** | 难，保留原走廊集结，增同房间/异向版本 | 检验错位门洞、局部观测遮挡、门洞竞争和候选遗漏。现有为五房间办公室代理。 [几何与起点](../local-runs/navmaps19/maps/offset-rooms/geometry.json) |
| 4. **Zigzag Baffle / 窄版** | 难，原偏西起点，新增独立预注册合法位姿组 | 检验多段遮挡、同口合流、长路径成本和东段遗漏。宽版作为发布回归或可通行对照，两个版各用独立分母，不替换原件。 [窄版几何](../local-runs/navmaps21/maps/zigzag-baffle-hall/geometry.json) · [窄版问题证据](../local-runs/ps25/zigzag_diagnosis.md) · [发布宽版](../inputs/scenes/navigation-stage-v1/zigzag-baffle-wide-v1.json) |
| 5. **OpenRing6301** | 中，保留原集结构型，另登记异向与环上分散起步 | 检验绕行选择、环路分工和错时路径冲突。 [原场景](../local-runs/ps25/scenes/p04.json) · [跨拍互阻证据](../local-runs/ps25/post-exit/p09/stalls.json) |
| 6. **Pillar / Alcove** | 中，保留原分散/偏西起点，加入近距变体 | 检验遮挡收益、线视和侧龛错车。固定地图与柱体几何，单独冻结姿态组。 [原几何](../local-runs/navmaps21/maps/pillar-pocket-gallery/geometry.json) |
| 7. **Bottleneck**，新增可验证单车道 | 难，两端相向、同侧排队，备停车侧龛和退避位 | 检验预约、等待、放行、目标持续占用、主动退避。用不同 SDF 版本定义可并行/单列有让行位/必须退至避车区，另有刻意无解的专项负对照。 [现有机器人足迹](../local-runs/base26-v2/h02/navigation-controller-revision.json) · [连续扫掠依据](https://www.ijcai.org/proceedings/2019/0006.pdf) |
| 8. **Intersection / cross-corridors** | 中至难，保留西南路口集结，增加三方向进入 | 检验两车同时到交叉点、三车等待资源和可用环路，区别不同通行方向和死端。 [原几何](../local-runs/navmaps19/maps/cross-corridors/geometry.json) |

Corr6201、T 分岔和历史 4202 可做开发、回归或按计划纳入扩展对照。大型复杂室内的评价边界、运行时间和传感器尺度仍缺资格，适合作为完成小环境后新增的泛化资产。正式名单冻结前应登记每图障碍占比、机器人可达面积、门洞/通道最窄宽度、出入口图的节点、死端和独立环路、潜在同时竞争的资源数，以及三机实际起点、yaw、间距、初始可见区叠加率。物理种子、几何种子、初始位置/朝向种子分字段登记并配对，避免把随机物理初始化误作几何或起点泛化。图有多组起点时，逐组校验同一连通空间和分母是否一致。若场景几何、分母或任务定义修订，留档两版并对有关方案统一复测。 [PS25 起点审计](../local-runs/ps25/fixture_audit.md) · [已发布种子冻结范例](../local-runs/base26-v2/SEED_SCHEDULE.json)

### 5.3 EXP-02 小场景与验收观测

| ID | 场景 | 需要保存并核对的证据 |
| --- | --- | --- |
| S01 | 两车在十字口同时进入，取 f08 的交会关系 | 已验路径各有目标归属，真值同时间区间及距离，等待和通过顺序。 |
| S02 | 两车相向进入单车道，两端均可等待 | 预约持有者、入口未获放行的等待、车尾净空后释放。 |
| S03 | 三车争同一房门，门外安全排队 | 到达顺序、独占区、超时和无饥饿；三机最终各有真实可用目标。 |
| S04 | 三车同一区域紧凑起步，复用旧房间朝向并加合法异向组 | 首目标和完成/取消、地图切换、机器人分离，以及每车实际进展。 |
| S05 | 停车机器人占住另一车唯一可行路线，旁有退避位 | 定位阻塞归属、受阻路线、可执行让行目标和本车主动退避。 |
| S06 | 三车受三个资源限制形成相互等待 | 每条等待边、时间重叠、依赖环形成与解除，分辨空闲无候选。 |
| S07 | 一车实际执行延迟，超过原进入窗口 | 进度滞后、旧预约失效、停在可等待区域并重约，核对真实轨迹。 |
| S08 | 地图出现新占用或探索目标变化 | 地图版本、旧路径失效依据、真目标撤销、重规划和恢复。 |
| S09 | 刻意无可行解的窄道、无避车区或终点持续占用 | 用几何或确定模型证明任务不可行，区分搜索超时与无解，核对原安全停止和结果标签。 |

S01、S04、S05 优先整理已有证据。首批最小实跑建议为 S01、S02、S03，随后扩充其他专项。九类专项的统一工单见 [实验协议](EXP01_EXPERIMENT_PROTOCOL.md#1-专项工单)。对每个场景先冻结目标、可行性、动作条件及预期事件，保留成功、未达、缺测、接触与安全停止。已有记录只支持上述失效家族及其证据强度。新场景、阳性检测标定、难度参数和正式对照均须后续阶段执行。 [互阻现场和离线复盘](../local-runs/rc24/f07_f08_coordination.md) · [起步解除线索](../local-runs/rc24/startup_diagnosis.md) · [五图专项证据](../results/plain-selector-multimap/README.md)
