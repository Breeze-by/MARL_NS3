# EXP-01 多机器人路径协调与 Nav2 接入设计

审计日期为 2026-12-10，代码基线为 `main` 的 `8ff11ea370ea13cb646ef435697d38584fdeef5b`（`MR3-STAGE-V2-COMMUNICATION-v1.0.0`）。本文完成源码、归档工单、论文及参考实现的只读审计。C1、C2 的接口和验收属于后续阶段设计，运行验证待 EXP-02/03。

**选型建议。** C0 保留 `base26-v2`、`room-observed-gain-rate-v1` 和 `room-counterflow-v1`，走原 A0 执行链。C1 先做固定优先级 CA* 时空预约，再用同搜索模型验收 SIPP 低层。C2 先做基本 CBS，以低层最短时空路径和总到达代价为准。C1、C2 共用一个受控路径执行器，先验证等待、放行和停止，再比较求解器。涉及地图拓扑、传感器输入或 Nav2 参数的实验改动均单独登记。[阶段导航发布](releases/navigation-stage-v2.0.0.md) · [Silver 原文](https://ojs.aaai.org/index.php/AIIDE/article/download/18726/18503/22369) · [Phillips 与 Likhachev 原文](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf) · [Sharon 等原文](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf#page=1)

## 1. A0 实际运行链与 C0

选择两组有归档见证的执行路径。导航定版 `h02` 的 READY 工单和进程记录绑定本机 `local-runs/base26/bootstrap.py`，仓库发布了对应选点入口 `plain_bootstrap.py`。12 月通信配对的 A0 首轮 `f01` 绑定仓库 `four_transport_plain_bootstrap.py` 和四路 launch 包装，验证 A0/直连/零附加持留、ROS 域 92 及原 V4 版本。两个入口均安装 `Allocator` 同拍检查，在原共享地图 HQ 安装后附加协调与确定性选点。launch 按工单环境加载实跑 Nav2 配置，由运行日志、启动生成 YAML 和动作列表交叉定位。历史本机路径附在下方证据中，离开本机时按发布交接恢复。[h02 READY](../local-runs/base26-v2/ready/h02.json) · [h02 实际 HQ 启动](../local-runs/base26-v2/h02/base26-hq-bootstrap.json) · [f01 READY](../local-runs/stage-v2-transport-five/ready/f01.json) · [f01 实际 HQ 启动](../local-runs/stage-v2-transport-five/f01/base26-hq-bootstrap.json) · [导航入口](../net01/navigation_stage/plain_bootstrap.py) · [四路入口和合同](../net01/navigation_stage/four_transport_contract.py) · [实际 launch 分流](../net01/run_network_case.py#L603) · [交接](../tools/stage-v2-communication/README.md)

| 关节 | 实际实现和接口 |
| --- | --- |
| L3/L4 地图与定位 | V4 初期每车使用自己的 SLAM 导航图。HQ 等三车均有真实、带 UUID 的成功目标，然后发布 `/shared_navigation/activate`。HQ 收齐带同一激活时间的三个机器人视角融合图才切换候选导航栅格。Nav2 全局静态层接收每车的 `/<robot>/shared_navigation/map`，激活前该入口转发本车原图。v2 保留逐次扫描匹配并关闭 SLAM 自动回环。规划坐标可统一到 `merge_map`，执行须按记录的 TF 投影到各车 `map`。 [共享切换源码](../net01/shared_navigation_map.py#L139) · [v2 SLAM 启动](../net01/navigation_stage/continuous_slam_launch.py) · [h02 实际参数](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) |
| L2 全局规划 | `GridBased` 使用 `nav2_smac_planner/SmacPlanner2D`，已绑定包版本 1.1.20，目标容差 0.5 m，允许未知格，无降采样，有内置平滑。全局和局部代价图 0.05 m/格，配置机器人半径 0.25 m。全局图跟踪未知；候选目标及已执行目标另受 HQ 的新鲜地图、占据和原合法性门限制。 [规划条款](../net01/config/NAVIGATION_SMAC2D_FLOOR_V4.json) · [launch](../net01/nav2_smac_launch.py) · [h02 生效 YAML](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) · [目标门](../net01/nav2_goal_guard.py) |
| L2 控制和内部恢复 | `FollowPath` 控制插件为 DWB，20 Hz，以 `ObstacleFootprint` 评价足迹，前进上限 0.26 m/s，角速度上限 1 rad/s。目标检查器容差为 0.25 m / 0.25 rad；Nav2 内部进展检查为 10 s 内 0.5 m。当前 `NavigateToPose` BT 以 1 Hz 重新调用 `ComputePathToPose`，再将输出交给 `FollowPath`，控制上下文失败可触发 0.30 m、0.05 m/s 的 BackUp，外层还有清图、Spin、Wait 和 BackUp 恢复。 [h02 生效 YAML](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml#L118) · [控制器 launcher](../net01/nav2_footprint_critic_launch.py) · [实际 BT](../net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml) |
| L5/L6 派车与闭合 | `GZHeadquarters.allocate_common()` 从 `Allocator.get_observation()` 获取地图、候选与约束，策略选择 `JointAction`，`Allocator.apply()` 先保留本拍目标。继承的 `HeadquartersControl.send_goal()` 把 `merge_map` 目标变为车端 `map` 位姿，经异步 `NavigateToPose` 请求；回调守住 token 与真实 UUID，记录反馈和终态。HQ 另有 20 仿真秒 / 0.5 m 的源里程跨恢复进展检测，它发出原目标取消，等真实终态后才闭合。 [HQ 调度](../workspace/gz01/headquarters.py#L176) · [目标动作回调](../workspace/src/multi_robot_exploration/multi_robot_exploration/control.py#L192) · [UUID 日志](../workspace/rl04/ros_headquarters.py#L57) · [跨恢复进展](../net01/nav_progress_guard.py) · [阈值配置](../net01/config/NAVIGATION_PROGRESS_OWNED_GOAL_V1.json) |
| 路线上报和在途检查 | 三车 `/<robot>/plan` 是 Nav2 实际发布的空间折线。Path 没有动作 UUID。HQ 用已接受的 token/UUID、请求帧、计划晚于接受、终点差在规划容差以内、计划和位姿年龄均不超过 2 仿真秒，以及可用的计划时刻 TF 做归属核验。共享激活后，尚在执行的合格路线投影到 `merge_map` 并裁去已经历的部分，再检查候选起始 0.442 m 对在途剩余折线的 0.55 m 几何净空。来源不满足条件时该条路线不会参与当前快照。 [路线接收与归属](../net01/active_route_guard.py#L21) · [V4 前缀来源](../workspace/gz01/headquarters.py#L118) · [实跑话题](../local-runs/base26-v2/h02/topics.txt) |
| C0 同拍路线和邻机约束 | 初始 V4 比较候选起始 0.442 m。共享激活且至少两车空闲时，`room-counterflow-v1` 在候选生成中收集通过本机及活动路线检查的 Dijkstra 空间前缀，取 1.5 m，计算折线段间的最短距离，低于 0.55 m 的异车候选对加入 `candidate_conflicts`。终点互斥也进入联合约束，活动路线检查则直接令单候选失效。HQ 邻机目标和可达区净空还叠加来源于 ROS 的对方位姿。h02 实际使用邻机几何 **v3**，Nav2 Keepout 原始邻机体几何半径 0.30 m、邻机后膨胀 0.55 m，原墙膨胀也为 0.55 m。HQ 的 0.55 m 是中心净空规则，数值与膨胀相同但对应不同对象。 [同拍检查](../net01/room_coordination/route_admission.py) · [最短折线距离与掩码来源](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py#L76) · [联合动作](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py) · [邻机掩码](../workspace/gz01/peer_keepout.py) · [h02 几何见证](../local-runs/base26-v2/h02/navigation-peer-geometry-revision.json) |

C0 给 L5/L6 提供几何准入，过门先后、路线占用时间、定点等待和互让均无预约协议。行为树的 Wait / BackUp 属于单车恢复，无等待依赖图或协同退避目标。当前策略的联合 `WAIT` 是任务分配动作；没有 `WAIT` 输出时，执行层仍需要能有计划地暂停。C0 的空间前缀和活动路线门与候选、分配已经耦合，C1/C2 接口应显式处理这项差异。[C0 安装](../net01/room_coordination/route_admission.py) · [联合动作合法性](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py) · [单车恢复 BT](../net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml)

历史 `nr23f/f08` 的 G40 同批候选轨迹前缀估算最小间隔约 0.17 m，随后两车目标中止并长期被邻机净空挡住。复放 C0 对该决策拒绝六对候选，改选的前缀间隔约 1.15 m，证明的是几何准入效果。现有轨迹与事件支持“潜在交会后净空封锁”，0.17 m 是候选路线量，约 0.565 m 是后续车间距离，物理接触需要独立证据。历史 `nr23f/f07` 和 `rc24/r01` 的关键链是 `tb2` 首任务进展不足取消、融合未激活、邻机掩码覆盖 `tb2` 种子点、`tb3` 无可选前沿。离线挪开 `tb3` 后分别恢复 3 和 2 个候选，是互锁的干预复算，仍需闭环复现。C0 的后激活 1.5 m 门覆盖不到该启动失效，未来 C1/C2 的执行安全要从本地图阶段开始。[f08 决策复盘](../local-runs/rc24/f07_f08_coordination.md) · [f08 原始结局](../local-runs/nr23f/post-exit/f08/stalls.json) · [f07/r01 启动诊断](../local-runs/rc24/startup_diagnosis.md) · [已发表批次结果](../results/room-coordination/README.md)

导航定版 A0 三图 12/12 达到 T95，历史 `h02` 为 42.33 仿真秒并通过安全停止。这支持冻结配置作为初始探索对照。已发布的定版地图含较宽通行空间和分散起点，这批覆盖结果不足以回答窄瓶颈的互让、死锁恢复和接触漏检。 [独立验收](../results/navigation-stage-v2/README.md) · [h02 验收见证](../local-runs/base26-v2/post-exit/h02/acceptance-witness.json) · [定版地图条件](releases/navigation-stage-v2.0.0.md)

## 2. 原始算法与复现边界

| 候选与已核对的原文 | 输入、输出和查验重点 | 本项目拟采用的层次 |
| --- | --- | --- |
| **C1a CA\***。David Silver, *Cooperative Pathfinding*, AIIDE 2005, pp. 117–122。阅读 CA*、HCA*、WHCA* 章节、图 1 与试验。 [出版 DOI](https://doi.org/10.1609/aiide.v1i1.18726) · [会议全文](https://ojs.aaai.org/index.php/AIIDE/article/download/18726/18503/22369) | 给定图、起终点和规划顺序，逐车在 `(v,t)` 上用 A*，可等待，预约前车经过位置及其占用时段。原论文强调预约可表示机器人扫过的时空区域，并给出顺序导致失败的例子。HCA* 加静态抽象距离，WHCA* 才限制时空深度并分段规划。固定前车路径条件下单车可最优；整个团队依赖序位，通常不完备，也无团队最优保证。设 `H` 为时步上界、`V/E` 为基图顶点/边，显式低层可达状态至多 `O(H·abs(V))`，候选转移至多 `O(H·(abs(V)+abs(E)))`，另计队列与预约查询。 | 首先复现离散图、顶点和边的占用、等待、确定性固定优先顺序。先验用小图确定最短路，保留原论文式顺序反例。在线版另设时间上限、不公平等待处理、实体尺寸裕量与通道令牌。固定顺序的用时比较和改序恢复按不同记录记账。 |
| **C1b 优先级 SIPP**。Mike Phillips、Maxim Likhachev, *SIPP: Safe Interval Path Planning for Dynamic Environments*, IEEE ICRA 2011, pp. 5628–5635。阅读 Fig. 4、§III、定理 1–3 与 PR2 实验。 [实验室页](https://sbpl.github.io/publications/sipp-icra11/) · [原文](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf) · [DOI](https://doi.org/10.1109/ICRA.2011.5980306) | 将已知动态障碍轨迹在配置 `q` 的碰撞时段取补集得到最大安全区间 `I`。状态按 `(q,I)` 合并，代价记录最早到达时刻。后继需能在当前区间合法等待、整段移动无碰撞、到达相邻配置的安全区间。状态规模为区间总数，若每个配置至多有 `K` 段占用，状态上界为 `abs(V)·(K+1)`，转移开销仍取决于区间及边碰撞检查。原文在预测已知、可安全等待和精确转移条件下证明单车时间最优及完备；集成高优先级固定路径后，团队仍继承优先级法的限制。 | 以 C1a 已验证的预约生成器供数据，把离散低层切换为安全区间低层。相同离散时域和边冲突定义下，和 CA* 低层对拍可达性及最早到达，再比较状态展开数、构造区间开销、规划延迟。工程转向、时延裕量和冻结/续订是本项目适配。 |
| **C2 CBS**。Guni Sharon、Roni Stern、Ariel Felner、Nathan R. Sturtevant, *Conflict-based search for optimal multi-agent pathfinding*, Artificial Intelligence 219 (2015), pp. 40–66。阅读 §2、§4.1–4.3（尤其 §4.2.5）、Algorithm 2、§5，§7–8 用于区分代价变体及 MA-CBS。 [原文](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf#page=1) · [DOI](https://doi.org/10.1016/j.artint.2014.11.006) | 根 CT 独立求各车最短路。高层以 `sum_i arrival_cost_i` 从 OPEN 弹最小节点，找顶点同占 `(i,j,v,t)` 或同一时间反向换边 `(i,j,u,v,t)`。分别对两车正在冲突的顶点或有向边加约束，生成两个子节点，只重算被约束一车的最短路。低层允许等待，处理抵达后仍占目标的约束。子约束要覆盖所有可行解，低层最优使 CT 节点成本为下界。固定图与任务、正确冲突模型、系统搜索预算不截断时，定理 1 和 3 分别支持模型内最优、存在解时最终找到解。§5.2 指出，无解判定需要独立检验。低层规模与时间扩展图相关，CT 最坏随冲突数指数增长。 | 独立测试忠实保留基本 CT、双分支、时空 A* 和 SoC（总到达步数，等待计入，最后驻留仅参加冲突检查）。在线若加时间窗口、有限超时、足迹走廊或只在路网子图搜，标记为该图/时域下的 CBS 适配。连续扫掠、路段占用、位置容差需要额外校验及明确分支覆盖。 |
| **C3 ECBS，候补**。Max Barer、Guni Sharon、Roni Stern、Ariel Felner, *Suboptimal Variants of the Conflict-Based Search Algorithm for the Multi-Agent Pathfinding Problem*, SoCS 2014。阅读 Focal Search、Enhanced CBS、Theorem 2 与密度实验。 [SoCS 全文](https://cdn.aaai.org/ojs/18315/18315-77-21831-1-2-20210717.pdf) · [作者页摘要版](https://tzin.bgu.ac.il/~felner/2014/cbseShort.pdf) | 低层 focal 允许 `w≥1` 内的非最短路径，返回每车的开放表最小 `f` 下界。高层以这些下界的和计算全局下界，并在成本不超过 `w·LB` 的节点内优先减冲突。原文的总成本界为 `w·C*`，有别于两个独立次优界相乘的 BCBS。 | 仅在确认 C2 的主要瓶颈是已验收情景中的 CT 求解延迟后进入，先在固定小图核对界和完整错误分类。 |
| **C4 M\***、**C5 RHCR**，候补。Glenn Wagner、Howie Choset, *Subdimensional Expansion for Multirobot Path Planning*, Artificial Intelligence 219 (2015), pp. 1–24。Jiaoyang Li、Andrew Tinka、Scott Kiesel、Joseph W. Durham、T. K. Satish Kumar、Sven Koenig, *Lifelong Multi-Agent Path Finding in Large-Scale Warehouses*, AAAI 2021。 [M* 原文 §4.3](https://publications.ri.cmu.edu/storage/publications/pub_files/2015/2/subdim_journal.pdf) · [RHCR 原文 §3–5](https://jiaoyangli.me/files/2021-AAAI-2.pdf) | M* 从独立策略出发，经碰撞集回传在局部增加联合搜索自由度，最坏扩到完整乘积图。原文在其图和代价模型下证明完备、最优。RHCR 将持续目标流分成窗口化 MAPF，每 `h` 步重算未来 `w≥h` 步的冲突，同一个窗口可包含目标序列。仓储原模型假设执行可遵守计划，论文对运动约束后处理有明确讨论。 | 三车阶段优先比较 CA*/SIPP 与 CBS，M* 等扩到规模问题再评估。在线可借鉴 RHCR 的滚动重算思想，先实现有限授权和安全停车边界。由于探索目标与地图未知，首版执行器只滚动承诺近段，研究登记中标为 RHCR 启发的工程机制。 |

### 代码来源与许可

| 仓库 | 实际许可与适用范围 |
| --- | --- |
| CA* 论文作者页与候选参考 | Silver 的公开出版页未找到由作者发布的 CA* 实现。A-D-Alamdari 的第三方 Python 项目明确提供 MIT 许可，README 的基本伪代码以顶点预约说明为主，边交换、几何占用和到达后驻留用独立金标准核验。优先按原文编写小型对照，可参考其输入例。 [Silver 出版页](https://davidstarsilver.wordpress.com/publications/) · [第三方实现与模型](https://github.com/A-D-Alamdari/cooperative-pathfinding) · [实际许可](https://raw.githubusercontent.com/A-D-Alamdari/cooperative-pathfinding/master/LICENSE) |
| SBPL 实验室 SIPP | 实验室将 SIPP 导向历史 ROS 发布。历史 `sbpl_dynamic_planner` 元数据标 BSD，面向 ROS 1 与旧导航接口。本轮未把独立历史包中各文件许可作为已核验，主库可见的 BSD 头也不能代替历史 SIPP 文件授权。适合用其概念及原文，不依赖旧 ROS 包完成首版。 [实验室软件索引](https://sbpl.github.io/archive/software/) · [ROS 历史包元数据](https://ftp.slackware.com/pub/ros/ros_wiki_mirror/sbpl_dynamic_planner.html) · [主库文件许可示例](https://raw.githubusercontent.com/sbpl/sbpl/master/src/planners/araplanner.cpp) |
| `libMultiRobotPlanning` | MIT。C++ 模板库，见实际 SIPP 安全区间输入、CBS 例子的顶点与有向边约束。可作为离线 CBS/SIPP/ECBS 的参考和结果交叉核验。示例用 Boost / YAML-CPP，项目现有 HQ 是 Python/ROS 2；无需为首版引入运行依赖。CBS 图环境须由调用者定义，安全闭环由本项目负责。 [许可](https://raw.githubusercontent.com/whoenig/libMultiRobotPlanning/main/LICENSE) · [CBS 样例源码](https://raw.githubusercontent.com/whoenig/libMultiRobotPlanning/main/example/cbs.cpp) · [SIPP 源码](https://raw.githubusercontent.com/whoenig/libMultiRobotPlanning/main/include/libMultiRobotPlanning/sipp.hpp) |
| `CBSH2-RTC` 与 `RHCR` | 两个仓库均为 USC Research License，教育、研究、非营利用途授予使用、修改与分发许可并要求保留声明，商业授权另列。前者含冲突优先、绕过、启发式、对称推理等增强，后者是 C++/Boost 的 lifelong 仓储示例。适合外部研究复核，首版按原论文写基本求解器，把两者留为文献和方法对照。 [CBSH2-RTC 源及构建](https://github.com/Jiaoyang-Li/CBSH2-RTC) · [许可](https://raw.githubusercontent.com/Jiaoyang-Li/CBSH2-RTC/main/license.md) · [RHCR 源及构建](https://github.com/Jiaoyang-Li/RHCR) · [许可](https://raw.githubusercontent.com/Jiaoyang-Li/RHCR/master/license.md) |
| `Continuous-CBS` 与 `AA-SIPP-m` | 两者实际 LICENSE 均为 MIT。前者是 Andreychuk 等连续时间路线参考，C++11、CMake/XML 独立程序；后者支持任意方向、尺寸、速度与朝向，有独立 C++11 路线代码。均需本项目补机器人状态、地图更新、FollowPath 约束和安全证据。优先参考连续冲突模型和配置样例，若移植保留各自许可与第三方文件声明。 [CCBS 仓库](https://github.com/PathPlanning/Continuous-CBS) · [许可](https://raw.githubusercontent.com/PathPlanning/Continuous-CBS/master/LICENSE.md) · [AA-SIPP-m 仓库](https://github.com/PathPlanning/AA-SIPP-m) · [构建](https://raw.githubusercontent.com/PathPlanning/AA-SIPP-m/master/CMakeLists.txt) · [许可](https://raw.githubusercontent.com/PathPlanning/AA-SIPP-m/master/LICENSE) |
| `gswagner/mstar_public` | 论文作者仓库含 ODrM* 家族代码。公开顶层没有核实到统一许可证；选用任何文件前应核对该文件授权。本阶段依论文分析该备选，不移植。 [作者仓库](https://github.com/gswagner/mstar_public) · [源码样例](https://github.com/gswagner/mstar_public/blob/master/python/mstar/modular_mstar.py) |

上述第三方代码均为源码和许可审查，尚未做编译、安装或 ROS 兼容运行测试。论文按链接引用；实际复现时记录来源版本、采用的原文算法、适配、模型及独立测试结果。

## 3. C1/C2 与现有系统的最小接缝

### 3.1 规划、授权、执行分开

冻结 C0 原入口，C1/C2 通过独立 A0 研究入口选用。保留现有 SLAM、融合、速度、DWB、足迹、邻机掩码和独立安全监督。第一组专项测试给出固定目标来隔离 L2.5。接入探索闭环时，L5 负责候选及地图可达性，L6 负责分配并保留任务，L2.5 负责能否安全进入、走哪段、何时进入或等待。现有 `Allocator.apply()` 到 `send_goal()` 的边界用于传递批次，C1/C2 共用后续执行和反馈适配。运行循环中求解在锁外，提交前重验快照和任务归属。 [分配调度](../workspace/gz01/headquarters.py#L176) · [任务保留与校验](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py#L431) · [CBS 原文 §4](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf#page=1)

| 拟议接口 | 最小数据契约 |
| --- | --- |
| `PlanBatch(snapshot, tasks, budget) -> PlanResult` | 快照含地图/TF 版本与仿真时刻、已知可通行图，三车可用的 ROS 位姿/时间/足迹、停着或正在走的实体占用、已承诺通道及段。任务含 `robot, task_token, target`，保留活动任务。C1 用共同图和占用表排序求解，C2 在相同图和物理占用边界上建 CT。结果携带地图/TF 版本、规划代数、每车运动与等待段、时间区间、关键通道、目标后驻留及规划诊断。 |
| `ValidatePlan(result, current_snapshot)` | 重检任务 token、起始可达性、地图局部变化、图到真实足迹扫掠、计划执行时限及停止边界。地图/位姿已变化时，只有仍满足既有保护和当前安全检查的提案可以提交。输出原因区分 `stale`、`invalid_model`、`timeout`、`no_plan_in_horizon`、`priority_blocked` 与明确的 `infeasible_under_model`。有时域上限或固定优先级返回失败时只报告对应模型/策略结果。 |
| `ExecuteSegment(plan_id, task_token, segment_id)` | 用每车本地 `map` 下的已验证路径片段向 `/<robot>/follow_path` 发动作，对应新 segment UUID。动作给 `controller_id=FollowPath`、`goal_checker_id=goal_checker`。记录请求、接受、真终态、TF/里程投影和实际入口/出口时刻。虚拟端点、门线和安全停车位按 §3.3 的几何条件设置。短段可与同授权范围内的邻段合并，资源释放需核对正确方向、完整足迹和最新占区证据。 |
| `ExecutionEvent -> HQ / 独立停止监护` | 统一事件至少含 session、robot、task token、plan epoch、segment UUID、资源与所有者、时间源、反馈状态和原因。动作拒绝、取消、异常均闭合当前分段所有权。仅整项探索任务真实完成后对 L6 和共享地图阶段报告成功；分段完成、计划等待与中间让行都保留原探索任务的承诺。 |

### 3.2 三种 Nav2 action 的用途

- **`NavigateToPose` 继续服务 C0。** 1.1.20 接受目标位姿和可选行为树文件；默认行为树自行生成、更新空间路径。只传 CBS/SIPP 的终点会失去指定路径、时间窗和等待约束，把中间点逐个交给默认行为树也可能被它另择路线或恢复移动。 [版本化 action 定义](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_msgs/action/NavigateToPose.action) · [项目默认 BT](../net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml)
- **`ComputePathToPose` 用于空间提案。** 输入终点、可选起点和规划器，返回几何 `Path` 和规划耗时，无运动授权语义。它可以生成路网种子、给定目标的单车导航证据或替代候选路线。CBS 低层仍需通过自身时空搜索绕开约束，单个 Smac 路径只足够做固定通道调度或基线提案。执行端调用规划服务后还要独立检查未知格、终点偏差与平滑后的扫掠体。任何并行查询对 `/plan` 的发布都应另贴自己已申请的计划标识，避免被旧活动路线观察器当成合法在途路径。 [版本化动作](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_msgs/action/ComputePathToPose.action) · [1.1.20 planner server](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_planner/src/planner_server.cpp) · [当前 C0 匹配字段](../net01/active_route_guard.py#L47)
- **`FollowPath` 用于 C1/C2 受控片段。** 与动作名称相同的 DWB 插件仍进行局部速度采样和足迹检验。1.1.20 action 带路径和插件标识，反馈为剩余距离和速度。控制器将路径交给 DWB 后以本机位姿和代价图算速度，无逐路径点的时间授权接口。`Path`/pose header 时间用于消息和变换，放行时间保存在协调器。经执行检查确认某段切角能保持在批准扫掠走廊内，方能授予该段。 [h02 动作端点](../local-runs/base26-v2/h02/actions.txt) · [版本化 FollowPath action](https://raw.githubusercontent.com/ros-navigation/navigation2/1.1.20/nav2_msgs/action/FollowPath.action) · [控制服务器](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_controller/src/controller_server.cpp#L332) · [DWB 路径跟踪源码](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp)

C1/C2 直接使用 FollowPath 时，C0 BT 的自主恢复链和 NavigateToPose 状态端点不再代表当前运动。最小安全改动是使独立 A0 UUID 注册、动作观察、按 UUID 取消、退出监督识别实际 FollowPath 端点，必要时覆盖其他经批准的运动 action。现有守护在 DDS 送目标前注册 UUID，现有外部停机向 NavigateToPose 执行取消并暂停 Nav2 生命周期，因此新入口须在接通底盘前用动作桩证明守护覆盖已排队、已接受和取消中三种状态。近段使用普通 FollowPath 跟踪，等待时停在安全点，无执行中的该段 action。若停点需要限速闸门，采用单一命令授权链，保留独立急停优先级，验证后再纳入实验版本。 [A0 UUID 注册](../net01/a0_runtime.py) · [定版外部停止链](../workspace/gz01/run_case.py#L434) · [Nav2 控制和停止逻辑](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_controller/src/controller_server.cpp)

### 3.3 预约如何兑现

**坐标约定。** 协调器使用 ROS 估计的公共 `merge_map` 作为唯一计划帧，关联同一快照的地图原点、分辨率、地图版本、仿真时刻和每车 TF。它是探索用的公共参考帧，Gazebo `world` 只用于独立真值评价。各车实际全局代价图为 `map`、局部代价图为 `odom`，三个命名空间中同名的 `map` 各有自己的 TF。每段一次性变换全部点和航向到目标车 `map`，统一 Path 与位姿的帧标签，保留源帧、变换时刻和代数。执行反馈从正确机器人 TF 回投 `merge_map`。禁止将单车 `odom` 坐标跨车直接比较、发送 `world` 或把 `merge_map` 数值仅改 frame_id。当前 TF 缺失、陈旧或改变足以影响门线与安全包络时，先停在已确认安全边界，再重新校验并提交。 [当前单车目标变换](../workspace/src/multi_robot_exploration/multi_robot_exploration/control.py#L104) · [实际帧配置](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml#L195) · [DWB 计划变换](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp#L411)

**虚拟端点与过线。** 已绑定的 Smac 规划容差 0.50 m 作用于路径提案，`FollowPath` 使用路径末点作为目标，经 `SimpleGoalChecker` 的 0.25 m / 0.25 rad 判断终态。配置 `stateful: true` 意味着一旦进入过 XY 容差区，后续可只检查航向；该检查也没有静止速度要求。因此门线不当作虚拟目标点，一个 `SUCCEEDED` 只闭合 segment UUID。以门外沿行进方向为正，若车辆车尾最大投影为 `b`，沿线定位/跟踪余量为 `ε`，段端点到出口线的前向距离 `d` 至少要满足 `d > b + 0.25 m + ε`，再验证完整目标容差区和制动扫掠落在已获授权的下游空间。入口前等待点同理留足前向足迹与停止余量。上式用于选点，释放仍依据新鲜实测位姿确认完整足迹离区及后续占用边界，原地转向、提前成功和取消时也走此规则。出口外宽度或长度不足时，延长同一区域的授权到下一处已验证可停位；无法组成这样的段时，记录当前执行适配不可行并留在受控等待。相邻虚拟点落入同一容差区的情况不拆成两个 motion action。 [Smac 与目标参数](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) · [1.1.20 取路径末点](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_controller/src/controller_server.cpp#L408) · [1.1.20 有状态目标检查](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_controller/plugins/simple_goal_checker.cpp#L87)

1. **用判断线和安全等待点切段。** 单车通道、门洞、交叉口均定义进出口、扫掠区和入口前可停车位。只有自身的近段有令牌、下游出口或让行位已预留、收到可信的空区和状态时，执行器才发送跨区段。整个通道长度可超出 1.5 m，但授权需包含出口占用及制动可达区。双向入口竞争用同一个资源 ID；允许两个方向同时进入前先验证两条独立物理车道。
2. **时间窗之外，资源由实际占用闭合。** 等待车不能抢先进入。已进入的车延迟时冻结冲突放行并扩展保留，等该车足迹离区、后方制动包络已离区且收到新鲜位姿后才释放。窗口过期、丢反馈、进程崩溃或计划作废时，其已占区域视为仍占用，独立守护确认停下或离开后再解锁。目标完成后仍将停车足迹保留为预约，直到下一任务有真实离位证据。
3. **采用仿真时刻和单调墙钟分账。** 预约、轨迹进度和分析以 ROS 仿真时间；进程 RPC/计算预算和链路失联用单调墙钟，写双时间戳。记录动作发送到接受、首次运动、通过门线、取消到零速等时延。以开发小图的测量冻结时步、路段制动界和裕量。规划上线只提交安全截断点之前的路径，地图新观测、目标取消/变化、TF 校正、外部障碍、DWB 偏离、占用预期落空或近段用完时重新规划。重算只取消未开始授权的部分或经确认可停的运动段；已承诺且正在占用的区域保持锁定。
4. **区分主动等待、卡住、死锁与活锁。** 执行器管理 `WAIT_GRANTED` 和到期原因，意图等待不让 Nav2 10 秒局部进展检查器空跑，也不能用重发目标无限重置实际卡住计时。HQ 的 20 秒保护在实际授权运动中使用新鲜 odom；协调等待独立限时并进入公平等待账本。等待图为车到所等资源的持有车，需同时看到环和一段时间的无净进展才判死锁。相同阻塞状态或相同授权/路径序列反复重现且无新增通行或任务进展才判活锁。恢复先冻结新放行，定位占用，再重新安排路径或分配顺序。活动提交阶段禁止不受控反复取消重派。
5. **区分可行恢复与不可恢复。** C1 独立验收固定优先序；在线恢复可用事先冻结的老化优先级或有限轮换，记录改序和等待代价。若有已观察并验证的退避位，向它规划恢复段并占用其路线和站位，待空位后重新授予。退避遵循差速转向和实际朝向限制。对无侧龛、两端空间封闭且要求两车交换位置的单车宽通道，按物理/离散模型分别证明无解；超时、窗口太短、固定序位失败则保留其自身原因。持续无法验证停止或占用时保持保护并把任务失败反馈给 HQ。 [原队列优先级反例](https://ojs.aaai.org/index.php/AIIDE/article/download/18726/18503/22369) · [RHCR 时间窗和执行假设 §3–4](https://jiaoyangli.me/files/2021-AAAI-2.pdf) · [冻结进展限制](../net01/config/NAVIGATION_PROGRESS_OWNED_GOAL_V1.json) · [实际停止验证](../workspace/gz01/run_case.py#L434)

### 3.4 离散模型与 Gazebo 的差距

- **空间。** 固定图上的顶点同占和反向边交换只是起点。在 0.05 m 网格中，相邻中心点可相距 0.05 m，远小于有效机器人直径。以已知空闲格构建通道图，静态障碍先按本车外形和不确定度做可通行校验。再对运动、原地转向和停车的实际扫掠足迹做时空互斥。可用同一保守圆盘作为首个检查模型，或用矩形等几何多边形提高利用率。按同一量测记录外形与定位、控制误差，使用朝向变化、顶点和边的连续扫掠及同向跟车距离来做最终授权。对 C2 扩展冲突，若约束双方各自正在执行的有界运动原语，必须证实两项原语在对应时间确会互斥、并证明分支覆盖，才可讨论扩展模型内的最优性。离散路径的无冲突属于各自模型，Gazebo/实车的无碰撞证据来自执行。 [h02 尺寸与代价图](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml) · [实际物理碰撞体](../local-runs/base26-v2/h02/effective_contact_robot.sdf) · [CBS §4.2.5](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf#page=1) · [CCBS 连续模型](https://arxiv.org/abs/1901.05506)
- **宽度。** 若用半径 `r_eff` 的圆盘，直线单车几何下限为 `2*r_eff`，两车并列几何下限为 `4*r_eff`，还需容纳测得的壁间和车间附加间隙。 `r_eff` 与实际 Gazebo 和 Nav2 足迹、栅格离散、定位及跟踪误差相关，安全闸距离另计控制和制动延迟。现有配置半径 0.25 m、原始邻机几何 0.30 m 和膨胀外缘 0.55 m 分别表征不同对象。几何下限需用实际代价地图硬边界、转向、停车和串行可通行性复核，软膨胀外缘不能直接代入物理车宽。 [邻机 v3 配置](../net01/config/NAVIGATION_PEER_BODY_GEOMETRY_V3.json) · [h02 生效参数](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml)
- **运动时间。** 采样上限 0.26 m/s 和 1 rad/s 仅说明速度限制。每条边的用时需含起停、转向及跟踪误差，合成到达窗用实测收紧。第一版离散验证允许格点式等时移动，但闭环必须验证差速转向可达和停稳。DWB 已有局部控制和障碍响应可能主动偏航或减速。执行适配按安全包络监控位姿误差、实际时刻和进度，到保护边界前重新授权。仅透过路径点或反馈距离做放行容易忽略预跟踪和末端容差。 [Nav2/DWB 参数](../local-runs/base26-v2/h02/peer_nav2_tb1.yaml#L124) · [1.1.20 DWB 源码](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp) · [SIPP §III](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf)
- **未知区域与启动。** 保留原 A0 共享激活和合法目标门。新协调器在本地图阶段合用可验证的保守视图和 TF 以约束近段。从 L5 接受 frontier/approach 终点，只授权已观测可走近段。存在相互不一致的占据证据时先求共同保守通过边界、等待观测后重算。若首任务迟迟无法启动，只通过明确的已知安全退避与让行解决。仿真真值完全隔离于协同规划、占用管理和执行决策，可进入独立评分或现有保护。 [原激活门与 freshness](../net01/shared_navigation_map.py#L139) · [启动互锁复盘](../local-runs/rc24/startup_diagnosis.md) · [项目证据边界](../PROJECT.md)

## 4. 独立测试、闭环验收与对照证据

### 4.1 独立测试先于 Nav2 动作

| 测试件 | 可核验的预期 |
| --- | --- |
| 十字网、两个目标互不重叠 | 两条最短路同步冲突，测试图只允许过同一中心一次。C1/C2 至少一车等待，预约窗口无顶点重叠。对已知两车各需两步且均于第 1 步到中心的图，CBS 的最优 SoC 为 5。 |
| 相邻顶点对调，含与不含可绕环/让行位 | 检测有向边交换，有限图联合搜索提供可解/无解标签。包含避让位时输出合法调度；仅一条无让行边时不会以顶点离散采样放过碰撞。构造固定优先级失败、改序或 CBS 可解的正例。 |
| SIPP 区间、目标驻留与移动时间 | 用多个禁用时段、边占用和区间边界校验最早合法到达；从已被禁止的起点、无可连接区间以及到达后被后续约束的情况检验正确拒绝。在相同模型上对拍显式时空 A*，验证等待期间及移动途中均安全。 |
| CBS CT 与复杂冲突 | 用穷举小型联合状态最短路径作为 SoC oracle；测试两子节点分支、第三车参与、循环探索、顶点与边约束、同代目标修改、时间窗故障、有限模型互斥耗尽和预算中止。记录低层展开与高层冲突树大小，超时样本保留。 |
| 执行状态机和假 action/TF | 输入延迟接受、拒绝、过时与乱序回调、同 token 换代、取消时晚到的接受、Nav2 提前成功但车尾未过线、切角进入未授权区域、虚拟端点间距小于容差、两车同名 map 存在非零平移和旋转、提交后 TF 更新，以及停住后无法再次出发。期望正确投影，无双动作，旧回调和提前成功均不释放资源，危险入口无非零授权，仿真时间暂停时单调墙钟监控仍运行。 |

独立实验保存地图/图、固定种子和起终点、输入与预期时空序列、求解代价和失败分类。优先以穷举小图得到解析或枚举金标准。C1 的时空低层、SIPP 时间区间与 CBS 的模型检验可各自对照参考实现。 [Silver §CA*](https://ojs.aaai.org/index.php/AIIDE/article/download/18726/18503/22369) · [SIPP Fig. 4](https://www.cs.cmu.edu/~maxim/files/sipp_icra11.pdf) · [CBS Algorithm 2](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf#page=1) · [MIT 参考实现](https://github.com/whoenig/libMultiRobotPlanning)

### 4.2 EXP-02/03 进入闭环的关卡

| 小场景 | 现场应记录的可解释结果 |
| --- | --- |
| ① 十字同时通行 ② 窄廊对向 ③ 三车同门 | 报告计划冲突数、真实进出与授权顺序、每次等待、最小间距及真实接触；对向用带等待位和必须退避两变体，记录退避开始、占区、离区及任务恢复。 |
| ④ 集中合法起步 ⑤ 前车阻挡 ⑥ 三车互相等待 | 先在已知地图和固定目标下验证自主分散和当地让行，再在本地图阶段挑战。检查启动门前能否安全放行、等待图、实际退避路线及恢复原任务。 |
| ⑦ 路径执行延迟 ⑧ 地图或目标变化 ⑨ 已知无解 | 人为延后某车实际离区，另一车保持停止；把变化注入单独标记的开发测试，检查旧计划作废并保留已占区域。已知无解要在给定预算内交付受控停止和解释，报告模型的可行性而非把 `timeout` 当物理不可行。 |

接触评价已有基座。h02 有带接触传感器的 Gazebo 模型和 `/<robot>/contacts`，实际 SDF 的 bumper 监测的是底盘 `base_collision`，频率 10 Hz，监督层收到非空接触状态记 hazard。车轮等其他碰撞体、采样间的短接触、两端重复上报及 QoS 漏收需要专项证明。EXP-02 用可控低速阳性、已知最小间距的阴性和短接触样本检查覆盖和时间戳，再决定是否增加仅用于评价的 Gazebo 接触记录。将碰撞形状对规范排序、按时间合并为同一事件，分别记车车和车墙。通过独立真值轨迹计算中心最小距离、足迹间隙和近距持续时间，测缺帧与时间偏差。原监督有 0.30 m 中心安全触发；新分析的风险阈值须单独冻结，和 C0 规划净空、确认接触分别报告。 [h02 生效 SDF](../local-runs/base26-v2/h02/effective_contact_robot.sdf#L18) · [实际传感器启动日志](../local-runs/base26-v2/h02/launch.log#L105) · [观测与保护源码](../workspace/gz01/run_case.py#L293)

进入正式闭环前，每项专项应在执行证据中核对批准路径、入口授权、实际位置与退出凭证的一致性，核查活动 UUID 均闭合、急停优先且实际停稳、意外取消没有提前释放占用。开发地图先冻结图分辨率、时间步、扫掠和制动裕量、等待和重算限时、规划墙钟预算、接触与死锁判定、归属和放行规则。失败保留按原因报告。RTK/源码审计阶段尚未实施这些测试，执行达标由后续计划评审后记录。 [冻结安全停止条款](../workspace/gz01/run_case.py#L434) · [h02 原验收](../local-runs/base26-v2/post-exit/h02/acceptance-witness.json)

专项先用固定目标比较几何准入、时间预约及资源执行。全探索再配对固定 F0/A0、地图、种子、起点和安全设置。原 C0 的几何门有时在 L6 前排除选项，原 C0 与 C1/C2 的探索性能差异包含候选准入和执行器差异。推荐留两层证据。第一层固定任务、共用图和执行器，仅比较 C1/C2 求解，用同样的超时与停止。第二层以原 C0 端到端结果为基准，将 C1/C2 按同一个约束位置接入，记录策略所见合法动作、被 C0 几何门拒绝但可预约的反事实计数、无法定位的任务与占用。若需要同执行器的对照消除 Nav2 执行影响，作为独立协调消融保留原 C0，并给共享执行器版单独编号。不得为不同求解器放宽基础净空或让不同保护机制决定成败。 [C0 掩码位置](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py#L389) · [C0 同拍检查](../net01/room_coordination/route_admission.py) · [A0 原基线](../results/navigation-stage-v2/README.md)

较早时间窗先解决碰撞与恢复证据，之后才开展多地图性能比较。每轮统一记录 T95/限时完成、末端覆盖和图质量，同时记录车车/车墙接触、最小间距、近距次数和持续时间、计划冲突与实际违规、等待/退避、死锁/活锁的判定及持续时间、真实取消/中止与重算、规划耗时、超时/模型无解、三车任务与距离。安全/有效性资格、运行失败、算法规划失败及任务未达分列保留。上报择优用同样场景和种子决定，判定以执行和接触证据为准。 [现有原始评价口径](../results/navigation-stage-v2/README.md) · [既有失败证据对照](../results/room-coordination/README.md)

## 5. EXP-01 决策与保留项

建议 EXP-02 先核对 `nr23f/f08` 与 `f07/r01`，再用十字、可让行的窄廊和无解窄廊冻结接触检测、间距、资源状态和真值隔离，作为 EXP-03 的共享验收件。EXP-03 先完成动作端点与独立保停接缝，之后才用 C1 及 C2 的近段规划进入同一执行器。当前未定的是扫掠与停止裕量、仿真时步和计算墙钟预算、停车位覆盖要求、退避原语，以及短时底盘接触的漏检程度，这些需要开发图量测。论文选型和本次静态审计已经完成；独立求解测试、ROS 2 action 联调和 Gazebo 闭环证据属于后续阶段。 [历史复盘](../results/room-coordination/README.md) · [原始导航/安全证据](../results/navigation-stage-v2/README.md)
