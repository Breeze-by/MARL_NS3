# EXP-01 探索候选生成与任务分配文献审计

审计日期 2026-12-10。项目基线为 `main` 提交 `8ff11ea370ea13cb646ef435697d38584fdeef5b`。本页为 EXP-01 的 L5、L6 配套说明。拟议接口、参数和离线用例供 EXP-04/05 实施和验收，结果栏仅使用已有发布证据。

## 1. 首轮基线

| 层 | 编号 | 基线及研究变量 |
| --- | --- | --- |
| L5 | F0 | 原 `rl04_approach_v2` 候选链，保留整图检测、观测前缀、排序截断及保护机制。 |
| L5 | F1 | WFD 双波前检测。保留共同目标适配，比较整图扫描与从机器人可达已知区域搜索。 |
| L5 | F2 | 与 F1 共用检测器，生成多个二维观测位置，按量程、视场和遮挡估计可观测未知单元。若 F1 经离线验证等价并退出正式闭环，F2 主臂改用 F0 边界，F1+F2 可作消融。 |
| L6 | A0 | `room-observed-gain-rate-v1`，在原联合合法集合内最大化团队收益率代理。 |
| L6 | A1 | Nearest Frontier。独立最近意向作为离线语义参照，共同准入下的最近候选分配作为闭环版本。 |
| L6 | A2 | Burgard 2005 Algorithm 1 的贪心分配与可见性衰减，使用工程候选和路径代价的适配版。 |
| L6 | A3 | 矩形线性和分配（LSAP）。用 SciPy 的修改版 Jonker–Volgenant 求解，路径冲突由共同准入层处理。 |

F1 与 F0 在单个连通、规则一致的地图上可能产生十分接近的候选集合。F1 的假设是局部波前减少无关栅格访问，并改变含不连通已知区域的检测范围。F2 检验原边界长度代理无法区分的观测视角。A1、A2、A3 分别测量局部最近、可见性协调和线性全局匹配，保留三者的独立求解语义。已有三图 A0 导航验收为 12/12 达到中央 T95。后续 Rooms6101 单图的四通信条件比较使用了同一冻结候选链，简单规则和固定 PPO 各 20/20。该结果给出发布基线的表现，外部传统算法仍待比较。[导航发布](releases/navigation-stage-v2.0.0.md) · [通信运行交接](releases/stage-v2-communication-v1.0.0.md) · [40 轮数据](../results/navigation-stage-v2-communication/README.md)

## 2. 代码基线与最小接入点

- 实际阶段 A0/四路入口的候选与策略来自同一套 Allocator。`four_transport_plain_bootstrap.main()` 把项目路径插入搜索路径，给 `Allocator.get_observation()` 安装路线补丁，并在共享导航图 HQ 安装后接入 `room-counterflow-v1` 和 `ObservedGainRatePolicy`。常规阶段导航有独立的 `plain_bootstrap.py` 入口。应通过新配置显式选用研究实现，冻结版本的入口继续绑定原 F0/A0/C0。[四路入口](../net01/navigation_stage/four_transport_plain_bootstrap.py) · [阶段导航入口](../net01/navigation_stage/plain_bootstrap.py) · [路线补丁](../net01/room_coordination/route_admission.py)
- F0 实跑由 `candidate_clearance.py` 在观察调用内把 `frontier.costmap()` 临时绑定为圆盘膨胀。以占据值 100 为源，半径为机器人半径 $0.25$ m 加半格对角线 $0.05/\sqrt{2}$ m，合计约 $0.285355$ m。历史 `frontier.py` 中的 7 格方形膨胀属于原实现。F0 在膨胀后的共享图整图标记四邻接未知的已知空闲格，再以八邻接 DFS 聚类。`rl04_approach_v2` 遍历按簇大小降序排列且大于两格的簇，以距簇质心最近的合格空闲格为代表。共同路由以本地和共享的已知空闲栅格为基础。`distances()` 用 SciPy CSR Dijkstra，直移代价为分辨率，斜移为其 $\sqrt{2}$ 倍，禁止切角。若共享边界可达但本地对该簇没有可达代表，`observed_approach()` 沿选中的共享路径返回本地已知段上最后一个通过检查且超出目标容差的点。遇已知阻挡即拒绝。斜边检查两侧支撑格。候选收益为簇栅格数乘分辨率平方。去重时使用 `traditional_score`（簇大小除以机器人到簇质心的网格距离加微量常数），最终从原候选顺序取去重幸存者的前五个。这一步仍可能在活动路线门前耗尽槽位。三机器人合计最多 15 个候选。实跑的 `peer-compact-v1` 将同批端点和已承诺目标之间的间距门设为 **0.80 m**，与空闲邻机当前中心的端点门为 **0.55 m**。[运行时圆盘](../net01/candidate_clearance.py#L20) · [HQ 阈值覆盖](../workspace/gz01/headquarters.py#L103) · [系统变体](../workspace/gz01/system_variants.py#L1) · [实跑见证索引](EXP01_L5_AUDIT.md) · [frontier.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/frontier.py) · [allocation.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)
- A0 通过 `joint_choices()` 按 `slot_mask()` 递归枚举行前缀。新目标 $j$ 的贡献为 $G_j \min(1,d_j/(2\,\mathrm m))/(5\,\mathrm s+(L_j+L_j^{\mathrm{remaining}})/(0.26\,\mathrm{m/s}))$，$d_j$ 是关联共享 Frontier 到其他本批新 Frontier 或活动/待接受目标的最小距离。无比较目标时折扣为 1。队伍效用为新目标贡献之和，并列取原槽位顺序最先者。KEEP 和 WAIT 无新目标贡献。活动任务保护、端点与路线冲突、条件 WAIT 和启用时的 `maximum-participation-v1` 共同限定合法前缀。`Allocator.apply()` 校验 `decision_id`、`map_version` 和任务所有权，先预留再派发。A0 的遮挡无关距离折扣及收益率目标属于本工程设计。[plain_selector.py](../net01/room_coordination/plain_selector.py) · [joint.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py) · [allocation.py](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)
- 建议在边界检测与候选适配之间定义纯栅格接口 `detect(map_snapshot, robot_seeds) -> frontier_regions`，其后复用局部占据、路线、目标预算、访问历史和净空检查。对照 F0/F1 时保持观测代表选择和排序政策，除边界簇语义外记录所有实际差异。F2 在同一适配层增加采样和观测分数，检测器通过明确配置选用，与 F1 或 F0 匹配。任务侧在 `policy.select(observation)` 下复用合法快照，拆出只返回分配意向的纯求解器，统一产生含三个机器人选择的 `JointAction`。候选在同一快照内用目标身份、实际可执行坐标和 Frontier 锚点分别表示，索引用于当前快照转译。`group_id` 只在当次检测内解释。共同准入须保留活动/待接受目标、单候选资格、端点/路线约束与现有拒绝原因。原 `slot_mask()` 的任意候选对冲突和按前缀开放 WAIT，不能用一张线性代价矩阵表达。代码基础与字段见 [Allocator](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py) · [条件掩码](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py) · [路线准入](../net01/room_coordination/route_admission.py)。

## 3. L5 原文和复现设计

### F1 Frontier 与 WFD

**Yamauchi，1997，IEEE CIRA，146–151 页。** §2.2 在证据栅格中按初始占据概率区分空闲、未知与占据，以邻接未知的空闲格为边界，连接边界格并以约机器人尺寸的最小区域大小筛除小簇。§2.3 选择最近可达且未访问 Frontier，抵达后扫描更新，进度超时则登记不可达并选下一个。原文在真实办公和实验室环境进行了演示，覆盖论证假定完美感知及运动控制。F0 的边界侧与该文相符，其固定膨胀、簇排序和本地已知区域前缀均属本工程适配。[1997 原文 §2–3](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf#page=2) · [DOI 10.1109/CIRA.1997.613851](https://doi.org/10.1109/CIRA.1997.613851)

**Keidar、Kaminka，2014，IJRR 33(2)，215–236 页。** §3 将 Frontier 定义在未知侧，即邻接已知空闲格的未知格。Algorithm 3.1 以机器人栅格位姿为起点，外层 BFS 扩展带开阔邻居的邻域，遇边界就调用 Algorithm 3.2 的内层 BFS。内层只沿满足边界谓词的格形成簇，外层/内层各有入队与完成标记。§5 分析检测代价与已知区域及边界周长的关系，§7 比较不同环境、已探索范围及 SLAM 粒子场景的检测时间。固定度栅格上，可按外层实际访问数 $N_v$ 与边界 BFS 访问数 $N_f$ 计队列代价 $O(N_v+N_f)$，最坏 $O(N)$。如果每次初始化整图访问标记或转换整图，占用和初始化仍有 $O(N)$ 成本，应与搜索耗时分别记录。FFD、WFD-INC 和 WFD-IP 是原文另外的算法，普通 F1 采用当前快照重新检测。[作者全文 §3、§5、§7](https://u.cs.biu.ac.il/~kaminkg/publications/papers/ijrr14.pdf) · [DOI 10.1177/0278364913494911](https://doi.org/10.1177/0278364913494911)

**F1 工程约定。** 每个有效机器人姿态从对齐的共享已知自由图起搜，保留按种子可见的簇来源，外层采用四邻接，内层以八邻接聚类。内核独立保留未知侧原始簇。向当前功能层输出时，投影到同一连通分量的邻接空闲格，去重后用共同代表、最小簇、局部可达和安全检查。原始簇大小与可用投影大小同时记录，供核查 WFD 的边界侧与投影差异。多个机器人共享同一可达分量时可复用结果，断开的分量由各自有效种子覆盖。地图注册更新后用新版本重算。原点、分辨率或边界改变时缓存失效。站位无有效种子时返回该机器人的诊断，种子修正需要沿用既有明确条件。合并图中的其他机器人观测可改变已知连通域，该差异应在离线图中单独测量。[原论文 Algorithms 3.1、3.2](https://u.cs.biu.ac.il/~kaminkg/publications/papers/ijrr14.pdf#page=5) · [现有目标筛选](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)

**ROS 2 实现参考。** `m-explore-ros2` 的 `FrontierSearch::searchFrom()` 从最近 `FREE_SPACE` 开始，沿四连通代价非增邻居做 BFS。`isNewFrontierCell()` 查找具有四邻空闲的 `NO_INFORMATION`，`buildNewFrontier()` 以八邻扩展，按 `size × resolution` 筛小簇，并用距离势减大小收益排序。上游 `Explore` 另含行动派发和进度处理，F1 借鉴检测源文件，不引入上游生命周期。审阅提交 `326cf8a0b487c34246bb8f3326afbcd69576dc60`，仓库 LICENSE 为 BSD 三条款，源文件版权声明也须按需保留。它是 ROS 2 `explore_lite` 移植参考，WFD 论文的学术依据来自作者原文。[固定提交的检测代码](https://github.com/robo-friends/m-explore-ros2/blob/326cf8a0b487c34246bb8f3326afbcd69576dc60/explore/src/frontier_search.cpp) · [导航节点](https://github.com/robo-friends/m-explore-ros2/blob/326cf8a0b487c34246bb8f3326afbcd69576dc60/explore/src/explore.cpp) · [许可证](https://github.com/robo-friends/m-explore-ros2/blob/326cf8a0b487c34246bb8f3326afbcd69576dc60/LICENSE)

### F2 Frontier 加二维观测位姿

**Stachniss、Grisetti、Burgard，2005，Robotics: Science and Systems I。** 原文用 RBPF 表达地图与轨迹的联合后验，评价沿动作路径获取观测后的期望联合熵差，再与行动代价权衡。§V 的 Eqs. 16–20 对可能观测积分，用采样粒子的地图进行 ray-casting 近似虚拟观测，并用经验统计近似触及未知栅格的波束的熵变化。论文报告真实机器人和仿真实验，且按路径步数和粒子数给出单动作评价的 $O(\ell(a)N_p)$ 依赖。原文 Eq. 21 用期望熵减少量减去加权路径代价，§VI 还区分 Frontier 探索与主动回访。F2 仅使用当前二维栅格的可见性估计，保留 SLAM Toolbox，并把估计位置限制在终点。[RSS 会议元数据与 DOI 10.15607/RSS.2005.I.009](https://roboticsproceedings.org/rss01/p09.html) · [作者全文 §III–VI](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/stachniss05rss.pdf)

**Bircher、Kamel、Alexis、Oleynikova、Siegwart，2016，IEEE ICRA，1462–1468 页。** §III 的增益是视场和量程内、视线未经过占据体素的未映射体积，Eq. 1 沿 RRT 分支积累按边代价指数折扣的增益，执行最优分支首段后重新规划。§V 的 Frontier 对照还对边界体素的可行放置和多个朝向分别估分。原文在 RotorS 上比较两个环境，并用六旋翼完成室内脚手架实验。工程采用其中的可见信息量和多个观测位姿思想，保留二维目标派发和原导航控制。论文作者实验室列出的 `nbvplanner` 是运行于 ROS 1/catkin、基于 OctoMap 的规划器，包清单申报 Apache 2.0，适合作为思路与源码参考。[第一作者机构记录与 DOI 10.1109/ICRA.2016.7487281](https://www.research-collection.ethz.ch/entities/publication/ae2aefd8-1e86-4601-bb36-fa175be18481) · [作者公开原文 §III–VI](https://www.researchgate.net/profile/Mina-Samir-Kamel/publication/303886335_Receding_Horizon_Next-Best-View_Planner_for_3D_Exploration/links/5a5f487d0f7e9b4f783cca87/Receding-Horizon-Next-Best-View-Planner-for-3D-Exploration.pdf) · [实验室代码索引](https://www.autonomousrobotslab.com/publications.html) · [包清单](https://github.com/ethz-asl/nbvplanner/blob/master/nbvplanner/package.xml)

**F2 工程约定。** 输入选定检测器的边界簇、未经导航膨胀的观测占据图、对齐后的安全可达栅格和激光有效配置。只切换观测位姿生成时，成对两臂共用同一个检测器。按冻结的采样间距、向已知侧退距及每簇上限产生可达端点，再用共同局部路径成本、足迹及净空门筛选。对每个端点 $q$ 发射按激光角域、距离上下限离散的射线，已知墙遮挡时停止。首轮采用每束计入遇到的第一个未知格即停止的保守模型。设 $\mathcal V(q)$ 为所有射线得到的未知格并集，$G_{\mathrm{view}}(q)=r^2|\mathcal V(q)|$。用增益降序、局部路径米制代价升序、格索引升序做稳定排序。优先给每簇一个代表，再填剩余槽，保留统一的 5/15 上限。若激光为全周且执行接口仍然只使用固定目标姿态条件，首轮只对位置搜索。若视场有限，评分朝向必须与实际可下发和测得的朝向一致，否则单列适配。观测用占据图、运动用安全膨胀图的区分避免把膨胀障碍当成实体遮挡。保留 `information_gain_proxy_m2` 的原簇面积定义供 A0 比较，新增 `visible_unknown_area_m2` 及候选可见单元集合或紧凑索引用于评价。F2 用该量选位姿、排序，主对照保持 A0 的收益输入语义。若研究要用可见面积直接替换 A0 收益输入，单开消融配置。$Q$ 个端点、每端点 $B$ 束、每束至多 $L$ 格时，预测复杂度为 $O(QBL)$，另计路径预计算与排序。量程、角步长、退距和预算在开发图冻结，用同一观测地图版本登记预测，对实际更新面积仅作独立事后评价。[Stachniss §V](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/stachniss05rss.pdf#page=4) · [Bircher §III、§V 原文](https://www.researchgate.net/profile/Mina-Samir-Kamel/publication/303886335_Receding_Horizon_Next-Best-View_Planner_for_3D_Exploration/links/5a5f487d0f7e9b4f783cca87/Receding-Horizon-Next-Best-View-Planner-for-3D-Exploration.pdf) · [现有候选契约](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)

**F3 暂缓。** Hassan Umari、Shayok Mukhopadhyay，2017，IEEE/RSJ IROS，1396–1402 页。作者 ROS 1 包同时有局部与全局 RRT 边界探测、过滤与任务指派，包清单申报 MIT。若选定的 Frontier 检测器仍稳定漏掉困难地图区域，可评估独立 RRT 提议生成，但预先固定随机种子与采样预算，保留共同 L6。[DOI 10.1109/IROS.2017.8202319](https://doi.org/10.1109/IROS.2017.8202319) · [作者代码](https://github.com/hasauino/rrt_exploration) · [包清单](https://github.com/hasauino/rrt_exploration/blob/master/package.xml)

## 4. L6 原文和复现设计

### A1 Nearest Frontier

**Brian Yamauchi，1998，ACM AGENTS，47–53 页。** 原文 §3 用各机器人自己的证据栅格，机器人共享感知更新并独立决策。每台找最近可达未访问 Frontier，维护本地的访问/不可达状态。原文用实体机器人在办公室演示。1999 年同作者期刊文章 *Decentralized Coordination for Multirobot Exploration*，*Robotics and Autonomous Systems* 29(2–3)，111–118 页，出版方摘要和可见正文节选确认同一独立决策与感知共享设定。本次未取得该文可读全文，A1 的方法依据采用已读 1998 全文及 1997 §2.3。[1998 全文 §2–4](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontier_based_explor.pdf) · [1998 DOI 10.1145/280765.280773](https://doi.org/10.1145/280765.280773) · [1999 出版页及 DOI 10.1016/S0921-8890(99)00046-9](https://www.sciencedirect.com/science/article/pii/S0921889099000469)

A1 的独立核心对每台空闲机器人取可执行候选中的最小已知自由路径代价，平手用目标稳定顺序，空行无意向。工作量 $O(E)$，$E$ 是有限机器人–候选边数。多个机器人可以产生同一目标意向。闭环版标为 **A1 准入适配**，使用共同状态/任务承诺与 C0 或已验收协调器。原始意向冲突时，按预先冻结的协调优先级从各自有序列表顺延至合法备选。没有备选时等待，或者由共同准入重分配。记录原意向、替补目标、未分配及原因，避免把准入获得的协同归给原始 A1。近远用共同米制路径。包括观测前缀时以本次实际执行端点的局部路径为首轮口径，`remaining_shared_path_m` 另外记录。[Yamauchi 原文 §3](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontier_based_explor.pdf#page=4) · [当前最短路和活动目标](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)

### A2 Burgard 2005 Algorithm 1

**Wolfram Burgard、Mark Moors、Cyrill Stachniss、Frank E. Schneider，2005，IEEE Transactions on Robotics 21(3)，376–386 页。** 正式年份是 2005，DOI 保留 `2004`。[出版记录](https://freidok.uni-freiburg.de/_/publication/117105) · [DOI 10.1109/TRO.2004.839232](https://doi.org/10.1109/TRO.2004.839232) · [作者全文](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf)

- **§II-A Costs。** 给每台机器人建立自身代价场 $V^i$，起点为 0，其余为 $\infty$。迭代从符合 $0\le p_{\mathrm{occ}}(v)\le\mathrm{occ}_{\max}$ 的相邻格 $v$ 更新 $V^i(u)\leftarrow\min_v[V^i(v)+\|u-v\|_2p_{\mathrm{occ}}(v)]$。原文的更新式权重取式内邻居格的占据概率，并以高斯卷积增加贴障碍或走窄道的代价。环境有限、步代价非负是收敛条件，沿代价场下降可回取路径。本工程共同 Dijkstra 的边权是米制长度，使用硬障碍及净空约束。要验证原代价项，可用合成概率栅格离线测试原式，与闭环米制适配分别标记。[原文 §II-A](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf#page=2) · [当前路径代价](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)
- **§II-B Eq. (1)–(2)。** 对 Frontier $t$，给定已指派位置 $\mathcal S$，$U(t\mid\mathcal S)=U_t-\sum_{s\in\mathcal S}p(s,t)$。若占据图 ray-casting 判定 $s,t$ 间有障碍，则 $p(s,t)=0$。无遮挡时，$p(s,t)=1-d/R$ 当 $d=\|s-t\|_2<R$，否则为 0。$R$ 为传感器最大量程。效用衰减可对多个目标累加。Eqs. (1)–(2) 和 Algorithm 1 采用减法，未规定把衰减后的效用截断到 0。原文先说明可统计传感器覆盖概率，之后采用上述线性近似。[原文 §II-B](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf#page=3)
- **§II-C Algorithm 1。** 先形成 Frontier 集合并为每台机器人计算每个 Frontier 的代价，初始化所有 $U_t=1$。每轮在未分配机器人与目标的配对中取 $\arg\max_{i,t}[U(t\mid\mathcal S)-\beta V^i_t]$，提交该机器人的分配，再对与该选点通视的 Frontier 扣减效用。论文报告分配循环 $O(n^2T)$，$n$ 为机器人数量，$T$ 为目标数。闭环实现还须计入每车路径场及选中目标到其余候选的视线测试。若平均单条射线扫描 $L$ 格，直接计算遮挡增加至多 $O(nTL)$。论文实现通常取 $\beta=1$。论文代价标度下曾扫描 $[0.01,50]$，工程米制代价对应的 $\beta$ 单位为每米，应在开发地图冻结。原文无限通信时还可在机器人到达、累计移动距离超阈值或经过时间超阈值时重算。[原文 §II-C](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf#page=3)
- **§IV-C Algorithm 2。** 对 $n\le T$ 个机器人和互异目标排列，最大化 $\sum_i [U(t_i\mid\{t_j:j\ne i\})-\beta(V^i_{t_i})^2]$。平方项倾向平衡长轨迹，全排列最坏 $T!/(T-n)!$。论文用随机搜索结合爬山近似该目标。在无结构、办公室、走廊三图上，每个环境和机器人数量每策略 45 次仿真，起点对齐。结果支持协同方式优于各自独立，随机组合优化相对 Algorithm 1 的小幅改善在该实验中未达显著，并增加计算成本。A2 第一轮复现 Algorithm 1 的核心，Algorithm 2 仅作为后续独立对照候选。[原文 §IV-C、Figs. 7–10](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf#page=6)

**A2 工程约定。** 输入共享占据快照、合法机器人–候选代价、已经承诺的目标、传感器量程。可执行端点代表本段实际可观测位置，候选附 Frontier 锚点或簇 ID 供记录。同一 Frontier 对不同机器人若投影成不同位置，分别保存可达性、代价和遮挡。对被选中的观测端点执行效用衰减。原始分配内核按全局最佳配对贪心，冻结占据阈值与射线过格规则。首轮由观测图的已知占据格阻断，未知穿越策略及相关误差单列记录。先用已承诺端点预衰减、只给空闲机器人新目标、精确同目标互斥、无可行边时等待，均作为工程适配记录。已提交 active/pending 继续 KEEP。涉及局部 `approach` 时，衰减仍按本次观测端点，避免用尚不能到达的共享锚点假定已有观测。原文贪心可能使某些机器人无目标，共同准入层需记录其重新选边、撤销意向或等待次数。论文正文和作者机构条目中本次未确认可直接移植的原始公开实现，建议依照伪代码独立实现并用手算用例验证。[原论文 §II、§IV-C](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf) · [冻结目标生命周期](../workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py)

### A3 线性任务匹配

**Jonathan Ko、Benjamin Stewart、Dieter Fox、Kurt Konolige、Benson Limketkai，2003，IEEE/RSJ IROS，3232–3238 页。** §3 Eq. (1) 写成在分配集合上最大化单对的期望效用之和减代价。Eq. (2) 的 Frontier 代价是最小路，位置假设代价包含到会合点及验证。Eq. (3) 的 Frontier 效用来自预期探索面积，假设效用以该假设概率加权。§4 讨论部分地图粒子滤波，§5.2 的两台 Pioneer DX2 试验中机器人会合检测还有人工确认步骤。本文提供机器人–目标加性分配建模先例。可复现的线性匹配探索策略有 Faigl/Kulich §V 的 HA 对照，Ko 的原文未指定 Hungarian 求解器。[Ko 作者原文 §3–5](https://aiweb.cs.washington.edu/research/projects/aiweb/media/papers/tmphqjK7x.pdf) · [DOI 10.1109/IROS.2003.1249654](https://doi.org/10.1109/IROS.2003.1249654) · [Faigl/Kulich §V–VI](https://imr.ciirc.cvut.cz/uploads/Papers-pdfs/Faigl15ecmr.pdf#page=4)

**A3 工程约定。** 用空闲机器人、共同目标 ID 和本地已知路径米数构造矩阵 $C$，最小化 $\sum_{it}C_{it}x_{it}$，每车一行、每个物理目标至多占一列。按实际目标单元合并同位置的 per-robot 候选，保留每台对应的原快照索引。不同位置的目标保留各自矩阵列，实跑 **0.80 m** 端点间距及其他配对冲突由共同准入层处理。无可达边置 $+\infty$。为每个空闲机器人提供专有 WAIT 虚拟列，正成本 $M>n\,C_{\max}$ 使有限实目标匹配数量优先于总距离，$C_{\max}$ 为矩阵有限实边的最大非负代价。全无有限实边时取任意正 $M$。活动任务行先固定为 KEEP。固定目标列顺序并记录库版本。对同主目标值的分配，闭环需固定确定性平手规则，不能靠任意浮点扰动改变真实代价次序。SciPy 文档和实现确认使用无初始化的修改版 Jonker–Volgenant / 矩形 shortest augmenting path，稠密实现以较短维 $s$ 作增广，较长维 $l$ 扫描列，最坏时间 $O(s^2l)$，输入矩阵 $O(sl)$。SciPy 项目及核心文件为 BSD 三条款式条文，项目已声明 `python3-scipy` 运行依赖。无需复制求解器代码。[SciPy API](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.linear_sum_assignment.html) · [1.8.0 核心源码](https://github.com/scipy/scipy/blob/v1.8.0/scipy/optimize/rectangular_lsap/rectangular_lsap.cpp) · [SciPy 许可证](https://github.com/scipy/scipy/blob/v1.8.0/LICENSE.txt) · [本项目依赖](../workspace/src/multi_robot_exploration/package.xml)

A3 的标准 LSAP 结果可含两条互相冲突的路线。首轮闭环以 **A3 LSAP + 通用路径准入** 命名，先求意向，再由共同准入按确定性规则选择或在受阻边剔除后重新匹配剩余机器人。被推迟的机器与拒绝原因单独计数。如果为了保留 C0 原联合可行性，进一步在全部联合合法动作上按「先最大参与、后最小总距离」选解，这个版本称「联合合法最小代价分配」，可作审计对照。它的搜索空间包含任意候选对约束，区别于单对加性 LSAP。共同适配应在正式配对前固定。如 WAIT 与原条件掩码冲突，使用合法前缀重选或返回无准入，而非伪造已执行任务。两类求解器不得在同一臂运行中隐式互换。[条件掩码和 WAIT](../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py) · [路线冲突来源](../net01/room_coordination/route_admission.py)

**A4/A5 暂缓。** Bautin、Simonin、Charpillet，2012，ICIRA，LNCS 7507，496–508 页。MinPos 按其他机器人中到某目标严格更近的数量给当前机器人排名，选择最低排名，目标排名相同时优先近者。Faigl、Kulich，2015，IEEE ECMR，给出 GA、IA、HA、MA、MinPos 及三层现实度的 Benchmark。其 MA 为先聚类再对簇内求旅行路线，部署的是近似 mTSP。它引入跨多个目标的承诺，在当前动态 Frontier 生命周期下需要额外控制变量。先用 A1/A2/A3 定位距离、可见性与全局匹配的效应，之后再依据复验问题选 MinPos 或多目标队列。[MinPos 作者全文](https://perso.citi-lab.fr/osimonin/OSimonin/travaux/icira2012.pdf#page=1) · [DOI 10.1007/978-3-642-33515-0_49](https://doi.org/10.1007/978-3-642-33515-0_49) · [Benchmark 作者全文](https://imr.ciirc.cvut.cz/uploads/Papers-pdfs/Faigl15ecmr.pdf#page=1) · [DOI 10.1109/ECMR.2015.7324183](https://doi.org/10.1109/ECMR.2015.7324183)

## 5. 编码前固定的独立验收用例

下列是待实施的离线验收。内核在固定网格或代价矩阵上验证，适配层另以同一冻结 observation 检查可执行性。测试输入只用合成场景或记录的观测快照。

| 对象 | 输入与检查 |
| --- | --- |
| F0/A0 回归 | 对冻结的 occupancy、机器人状态、已有承诺和路线证据，用原入口与新默认适配入口重放，比较候选顺序、路径代价、有效性、联合合法动作数、选择和拒绝原因。检查单机器人优先的 `trigger`、待接受目标 KEEP 和旧快照拒绝。 |
| F1 | 逐行为 `??????? / ?S.#.T? / ?..#..? / ???????` 的合成图，点及 S/T 为空闲，# 为墙，? 为未知。分别只给种子 S 和同时给 S/T。单种子仅报告与其已知自由区连通的边界，增加第二个种子后另一区出现。加入八邻接连续的斜边、占据夹角与凹形簇，检查唯一聚类、投影方案和可执行端点。缓存或新快照完成一格观测后，对应 Frontier 消失或移动。分别测量总栅格数与波前访问格数，复核两种算法在连通场景的边界侧投影差异。 |
| F2 | 同一 Frontier 两个可达观测点，墙遮挡一个点。沿 `q . ? ?` 投射最大 4 格的水平射线，仅计首个未知格。把第二格改成墙应返回空集。相同未知格多束命中只计一次。把一个未知格更新为空闲后，新周期应按新首个未知格重算。配置另一个高增益但局部不可达的点，应在共同准入拒绝。固定分辨率和格单位检查面积换算、确定性排序与版本绑定。 |
| A1 | 代价 $\begin{bmatrix}1&3\\2&\infty\end{bmatrix}$，两台机器人各自的最近意向均为第一列。交换优先顺序，检查准入后的替补/等待分支、原独立意向日志。加入欧氏近、绕路长和完全不可达三种候选，验证按路径代价选择。 |
| A2 | $R=4$ m、$\beta=0.2$ 每米，车 1 只有 $a$（1 m）可达，车 2 只有 $b,c$ 可达，代价分别为 2 m、4 m，距 $a$ 分别 1 m、6 m。无遮挡时车 2 对 $b$ 的评分为 $0.25-0.4=-0.15$，对 $c$ 为 $1-0.8=0.2$，选择 $c$。遮断 $a,b$ 视线后应改选 $b$。另外检查 $d=R$、两次相减后的负效用、初始效用为 1、保留已有承诺和不可达边不参与。用薄墙/对角验证可见性栅格判定。 |
| A3 | 代价 $\begin{bmatrix}1&3\\2&100\end{bmatrix}$ 应选第二列、第一列，总代价 5。加入全不可达行、少目标、平手、精确重复目标，核对专有 WAIT、最大实匹配数及唯一列。给两条匹配路线添加任意配对冲突，检查标准 LSAP 首解和共同准入后实际动作均被记录。小矩阵可用手工枚举或独立穷举比较最小总成本。 |
| F/A 联接 | 固定同一 `decision_id/map_version` 的机器人行、共享坐标、候选路径和 F0 实际过滤规则，检查最大候选数、同目标及 `candidate_conflicts`、多轮 KEEP/WAIT 退让、无执行权的候选、地图换代和审批前状态变化。进入闭环前能够复现并解释每一条「未生成、已屏蔽、有意向、未准入、已承诺」状态。 |

## 6. 可复现性与对照记录

- **L5 先做 F0/F1 离线等价性判定。** 对合成和归档观测快照固定圆盘膨胀、机器人种子、共同代表位姿、候选预算、可达性和安全门。对齐 Frontier 边界侧及坐标后，比较每车的可达候选、排序与截断后的目标、动作合法性和拒绝原因，记录检测耗时及已观测快照的适用范围。原始簇形态或遍历范围的差异若导致实际候选或准入改变，保留 F1 正式闭环臂。
- **保留 F1 时**，固定 L6-A0、协调器和共享图启用规则，比较 F0 与 F1 隔离检测器差异，再比较 F1 与 F1+F2 隔离二维观测位姿生成及排序的差异。**若离线证据支持 F1 与 F0 输出等价且省略 F1 正式闭环**，F2 的主臂使用 F0 检测器，比较 F0 与 F0+F2。F1+F2 保留为可选消融，可与 F0+F2 配对检查检测器差异。全部比较保留候选拒绝数、早晚期漏区、预测与实测新增面积，以及检测、投影、路由和观测估分的分项耗时。将其他机器人同期新增单元与无法归属的更新分开。
- **L6 主比较**为同一 F0 和同一协调器下的 A0、A1 准入适配、A2 贪心适配、A3 LSAP + 通用准入。统一快照类型、硬安全约束、候选预算、路径成本预计算和 map/API 生命周期。A0 固有的共享剩余路径及重叠折扣保持原状。A2 获得自身方法所需的已观测遮挡与量程。A3 获得共同目标身份。记录意向层结果与实际派发的差异、求解和准入耗时、每车工作量、重复探索、目标切换和等待。关闭 C0 的离线反例只用于验证原始求解器语义。
- **版本追踪**记录源码提交、冻结底座和配方、检测与分配实现 ID、上游可识别版本、地图和坐标变换、传感器有效值、特别是 F2 的射线离散化与 A2 用的遮挡阈值、量程和 $\beta$，以及新候选字段、准入重试和分组方式。每项对照在实验之前固定报告名与适配范围。本次交付为文献与接口审计，论文和开源资源通过链接引用。独立验收及闭环结果由后续实现阶段保存。
