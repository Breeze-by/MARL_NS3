# Waffle v3 安全修订 v2.3.0

[v3 工单模板](../../inputs/navigation-stage-v3/template.json)仅保留建单输入，初始执行权限关闭。新工单从 `tools.tb_t98` 建单和运行，沿用 `tools.tb_t98.baseline` 的定版流程，在退出审计成功后自动无损归档。固定 **F1 双波前检测、A2 效用衰减分配、C0 路线准入与任务保持**，新工单采用 **D0 本地网关**。原导航标签 `MR3-NAVIGATION-STAGE-v3.0.0` 和已有 `tbv3val19` 记录对应 `A0` 同域直连。本版不加载通行预约算法。旧的 `tools.tb_t98.batch` 保留供历史复现。

[安全修订定版](../../docs/releases/stage-v3-safe-v2.3.0.md) · [隔离通信定版](../../docs/releases/stage-v3-communication-v1.0.0.md) · [导航定版](../../docs/releases/navigation-stage-v3.0.0.md) · [入口源码](baseline.py) · [本机环境](../../docs/LOCAL_ENVIRONMENT.md)

新任务只记录中央首次通过地图质量检查且正确覆盖达到 95% 和 98% 的仿真用时。**T95 只记时，T98 触发正常收尾。** 同一张图可同时命中两项。自主从 G20 开始，未达 T98 时最迟在 G140 结束探索，安全保护随时优先。停稳和动作闭合另行核验。

独立评价器按中央实际收到的每张 `/merge_map` 判定，达到 T98 无需等到下一个分配点。中央默认每 5 仿真秒统一检查任务，忙车保持（KEEP），仅为空闲车选点或等待（WAIT），各车 Nav2 持续执行。

## 安全修订与 2 秒节拍试验

当前工作区使用 `waffle-f1-a2-c0-safe-v2.3`，保留 5 秒为默认值。建单时可在 `plan` 后添加 `--period-s 2`，运行时直接读已封存的节拍。两个周期需要分别建单。原通信发布标签及其工单保留原行为和成绩。新工单沿用固定的 D0 传输模板，实际分配时钟记录在 `tb_t98.startup_contract`。核对控制器 `startup_gate.json` 与时钟控制器的逐拍回执。

| 分配周期 | 首次派单 | 末次允许派单 | 未提前停止时的拍数 |
| --- | --- | --- | --- |
| 5 仿真秒 | G25 | G135 | 23 |
| 2 仿真秒 | G22 | G138 | 59 |

节拍控制中央重新分配的机会，也限定新目标的有效期。忙车延续已接受的目标，车端不会周期性重发或重置 Nav2。首次任务之后也检查同拍路线和在途计划。缺少在途路线、中央融合图源年龄超过 4 仿真秒或有任务正在撤销时，中央暂缓所有新派发。个别车的本地图或共享导航副本过期时，只暂停给受影响的车派发。中央订阅这些图的队列深度为 10，每次按实际源时间检查。撤销句柄保留到实际终态。拒绝、回执不符或 2 仿真秒内未闭合会触发保护。

[车端运动许可](motion.py)按已接受的目标 UUID 放行速度。空闲、等待接纳、拒绝、撤销和终态期间只允许停车。目标抵达或接纳时若已过一个分配周期，不能重新获得运动权限。车域实收禁行图超过 0.60 仿真秒或活动期间时钟停滞超过 2 宿主秒，触发停止锁存。独立的底盘保护在速度指令超过 0.20 仿真秒后将目标归零。最终停机和故障停车后，即使晚到普通速度指令也不能解除锁存。锁存、实际速度和停稳分别检查，物理制动仍需时间。

[工单内构建](motion_build.py)按[补丁](motion.patch)编译底盘和 SLAM。倒车纵向速度保留符号。本车 SLAM 图头记录经过校验的观测时刻，`info.map_load_time` 记录最后入图时刻。融合导航图仍用此字段记录激活批次。共享图审计逐车匹配时间戳和[栅格内容](map_identity.py)。端口收件与 Nav2 代价图实际应用仍是不同的证据。

### 安全修订 v2.3 的启动和退出核查

- [显示服务](display_boot.py)用 Xvfb 的 `-displayfd` 取得本次服务器实际分配的显示号，就绪后才启动仿真。核验 `<工单>.display.json` 中的进程、启动参数和回收结果。ROS 域号仍为 92。
- 保留三车各自生成成功和最后一次实体查询门槛。仅在 [tb3 实体只读查询](factory_query.py) 8 宿主秒超时时，先回收该次查询进程，再允许一次同参数查询。核对 `startup-factory-query.jsonl`、实际子进程输出及 `startup-spawn-events.jsonl`。其他失败不会靠重试放行。
- 新工单把[原生接触记录器](native_contacts.py)作为 Gazebo 世界插件加载，逐个物理步读取 ContactManager，独立于 ROS 底盘接触流。启动前核实真实首帧、世界、会话和进程身份，退出后核验已加载库、时间戳覆盖、结束标记及[分离、底盘和车轮标定](../../inputs/navigation-stage-v3/contact-manager/summary.json)。插件与 Gazebo 共用进程，`native_observer_returncode` 为空，不能用它判断监测完整性。
- 机器人中继在本车命名空间发布预标定的静态 `merge_map → map` 变换。中央仍通过 D0 接收 `/tbN/tf_static`，不从工单替代真实收件。
- 离线复核接触记录时，若最近已收到的时钟超过 0.5 宿主秒，只能用相邻的 10 毫秒仿真时钟边界核实带源戳的真实接触消息。下一条时钟也必须在 0.5 宿主秒内到达。线上保护保持原规则，不补帧。
- 动作状态上行从端口到网关保留 4 条历史，`gateway.continuity.action_status` 按预热、自主、收尾记录每次实际发布与捕获。停机期间、队列封闭前缺帧仍判不合格。
- 覆盖缺测时用 `coverage.samples`、`quality_valid_samples` 和 `quality_rejections` 区分无收件和全部被质量门拒绝。另查控制器 `hq_dispatch_deferred` 的阻塞车辆与源时间。原始质量阈值和 T98 停机规则保持不变。

[四图三种子节拍对照与分版修复验证](../../results/tb-cadence/README.md)

### 2026 年 12 月 20 日的 v1 同种子试跑

两轮共用单车宽度瓶颈图 `b1f1a2`、物理种子 1139976204、原生种子 2026124100 和相同的四个编译产物，通信走 D0。T95、T98 从 G20 计时。两轮各有 6 个目标成功，其余在停机时取消，全部动作已闭合。双源接触观察延续至确认停稳，均未见非地面接触。

| 工单 | 节拍 | 决策拍数 | 接纳目标 | T95 / 仿真秒 | T98 / 仿真秒 | 确认停稳 | 整拍计算耗时中位数 / 最大值（宿主秒） |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [tbsafe2a](../../local-runs/tbsafe2a/audit/b1f1a2.json) | 2 秒 | 16 | 8 | 8.75 | 33.34 | G55.10 | 0.669 / 2.299 |
| [tbsafe5b](../../local-runs/tbsafe5b/audit/b1f1a2.json) | 5 秒 | 7 | 7 | 11.04 | 38.15 | G59.80 | 0.717 / 1.140 |

两轮实时因子均约 0.25。2 秒配置的首拍早 3 仿真秒。单图单种子只验证可运行性，无法区分提早启动和后续节拍的贡献，也未验证无线丢包下的任务表现。

2 秒工单首轮离线审计遇到容器导入路径和网络参数摘要字段错误。保留原退出证明与失败日志，[离线复核](../../local-runs/tbsafe2a/audit-native.py)从本轮原始网络记录恢复参数并通过原校验。修正两处问题后，5 秒工单直接通过原流程。此前的 `tbsafe5a` 只建单，未启动。

## 新工单怎样隔离业务

[通信结构图](../../docs/WAFFLE_V3_COMMUNICATION.html#gateway)说明三车与中央控制端的业务分工，流编号见 [D0 逐流表](../../results/navigation-stage-v3-communication/flows.csv)。本入口写入 `tb_t98.transport=gateway-isolated-v2`。旧框架中的 `A1` 表示跨域本地代理，`ros_delay.condition=D0` 指不额外持留。运行需要 `direct_reference=false`，不允许直连回退。此设置不模拟无线传输。新单 AP 无线研究使用 [Light](../tb_light/README.md)。

| 位置 | 输入与处理 |
| --- | --- |
| 开始前 | 建单时封存 `prepared/<标识>.business.json`。只给中央业务提供车号、预标定起点、算法和任务标识、会话和传输选择等字段。空探索工单不含未来目标。场景真值、评价参考与保护输入分开。 |
| 机器人端 93、94、95 | 各车在自己的命名空间中建图、避障、规划和控制。只转发地图、里程计、TF、局部代价图、全局路径及动作数据。原始雷达、关节状态、速度指令和局部轨迹在本车和模拟硬件或记录器之间传递，不上行中央。整条 TF 消息仍含车轮变换。 |
| 中央控制端 C91 | 用实际送达的信息做融合、位置投影、F1/A2/C0 分配与禁行图计算。向各车发送目标、撤销、结果请求、融合导航图、健康状态、过滤配置和绑定掩膜。三台车的中继分别根据自己的收件切换。 |
| 仿真与监督 92 | 跨域的公共地图副本和控制器记录经流 89、95 送达监督器。在线停机用实际收到的任务记录和本地状态核对，进程退出后再查原日志。评价依据 C91 实收图。时钟、物理模型、独立保护和退出见证不为决策补齐数据。 |

D0 复用 [ROSDelayGateway](../../net01/ros_delay_gateway.py) 的完整消息队列。用 [MR3/1 协议与路由表](protocol.py) 核对业务源、目的、流编号和动作会话。新工单按周期检查网关输出话题的发布者和不同车命名空间之间的订阅。三个机器人各有一条本机双向 TCP 业务连接，监督副本 89/95 经单独的连接发送。每帧为 58 字节大端序报头及 CDR 或绑定包。收件人按会话、流、方向、序号和长度核验。项目以应用帧为测量单位，不将它当作 Wi-Fi 空口帧。

[启动器](isolated_launch.py)按车装配 Nav2、SLAM、状态发布与地图中继。每车只挂载自己的启动配置 `prepared/<标识>.tbN.json`、运行依赖和本端输出。中央只见其业务配置、策略与本端输出。可信监督器从外部读取记录。运行期保留 [按车网关端口](ports.py) 对模拟硬件、守护与生命周期的必要访问。端点和网关不能用实验真值补帧。

每次运行临时创建五套 [SROS2 域身份](secure_dds.py)。各业务端点在独立的挂载与 IPC 命名空间中使用本域凭据和仅环回的 Fast DDS UDP 配置，避免将消息写入对方不可见的共享内存。启动需要本机 SROS2、Fast DDS 和 Linux 嵌套用户命名空间。此处信任宿主、网关和启动器，未将各端部署到独立物理网络。原生时钟与移动模型仍随联合仿真初始化，业务进出 ns-3 的计数应为零。

### 怎样发现网关前后的缺帧

[隔离链路的队列配置](transport_qos.py)只用于新工单。每 0.1 仿真秒生成一次的绑定禁行图，传输队列保留最近 7 帧，覆盖原 0.6 秒收件窗口的两个端点。守护核验通过后直接转发原图 CDR，Nav2 仍只保留最新图。端口到动作代理的反馈队列保留最近 100 条。缓冲容量不会延长原有时效限制。

检查 `audit/<标识>.json` 的 `gateway.continuity`。先做全程匹配，再按源时刻分为预热、自主区间 [G20, 实际结束) 和收尾。缺失的禁行图序号分别见 `masks.tbN.missing_gateway` 和 `missing_bridge`，预热期未就绪的正常拒绝单列。反馈按端口发布与网关捕获的有序载荷逐条匹配。共享图按来源、时间戳、栅格内容和出现次数匹配，上行地图、里程计与 TF 以独立观察器实际取到的消息为参照。网关入队后另核对协议帧和交付。端口发布成功不能单独证明 Nav2 已使用该帧。

三个车域的端口每 0.5 宿主秒分别检查本域话题和服务。若发现越界端点或独占下行话题出现异常发布者，保留第一次异常并触发监督保护。连续性审核失败或子进程异常退出时保留原始记录和可核对的运行指标，不将该轮列为合格。

网关正常关闭并写入本会话的退出凭据后，启动器按车组织进程退出。不同车辆可以同时收尾，同一车域按实际退出事件逐项关闭，随后关闭车端网关端口，端口退出后才通过会话专用管道请求 [Gazebo 原生停机](server_stop.cc)。核验 `runtime.native_shutdown`、进程退出码及同会话的服务日志。实际停稳、动作闭合和时钟封存后，监督器停止重复发零。原有超时升级与异常退出记录保留。可以在 `launch.log` 搜索 `Waffle shutdown` 确认这一分支是否生效。启动不完整或缺少正常关闭凭据时沿用原退出流程。

## 存储与恢复

新入口在 `plan.json` 中记录 `post_run_archive=verified-zstd-v1`。新旧入口的工单分开使用。已经用 `tools.tb_t98.baseline` 建立的工单继续用原入口，原始产物不会被新入口自动处理。运行期间不压缩，也不改变导航和通信策略。

- 归档前要求 T98 达标、双源监测完整、未见非地面接触、动作闭合、实际停稳、进程退出和复制成功。未达、缺测、异常或监测不完整的工单保留原件。
- 归档范围包括网关记录、延时队列、源端收件记录、中央消费记录、独立观察日志和已关闭 ROS 录包的 DB3 分片。保留审计、轻量汇总、元数据、中央 CDR、源码、构建产物和绑定输入。压缩后若没有节约磁盘块，保留原件。
- 文件原位存为 `.zst`。在主机上使用 zstd、cmp、ionice 和 nice。每个文件都在解压流逐字节比对通过并落盘后才移除未压缩副本。已有同名文件不覆盖。
- 查看任务目录下的 `archive-status.jsonl` 和 `<工单>.archive.jsonl`。归档异常或目标冲突时，存储步骤单独报告并以 3 退出，已完成的实验判定保留。只补做归档用 `archive` 子命令，不重复启动仿真。需要即时回放时可在 `run` 后加 `--keep-raw`。

从项目根目录恢复单轮时，按剩余空间选择整个工单或单个文件。恢复会保留压缩件，遇到已有原件会跳过。旧脚本读取原名及 ROS 录包回放前先恢复，录包需要所有分片。

```bash
python3 -B -m tools.run_archive restore "local-runs/$TASK/$CASE.archive.jsonl"
# 只恢复单个文件
python3 -B -m tools.run_archive restore "local-runs/$TASK/$CASE/network-gateway.json.zst"
# 仅对已经结束、符合条件且需要补归档的新工单
python3 -B -m tools.tb_t98 --task "$TASK" archive "$CASE"
```

[历史批次与按目录恢复](../../archive/README.md)

## 查看参数

从项目根目录运行以下命令。它不会创建任务目录或启动 Gazebo。

```bash
python3 -B -m tools.tb_t98 --help
```

### 离线验证

从项目物理根目录（在工作区执行 `cd -P MARL_NS3`）运行建单测试和网关断链测试。两组测试都依赖本机 BASE 根环境、bwrap 和 ROS 2 Humble 的 SROS2 组件。后者在隔离的本机 ROS 环境中创建五个受保护的 ROS 域与测试端点，阻止网关转发后检查对端收件，再恢复交付。不启动 Gazebo、ns-3 或实际机器人。

```bash
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest -v tools.tb_t98.test_baseline tools.tb_t98.test_display_boot tools.tb_t98.test_factory_query tools.tb_t98.test_native_contacts tools.tb_t98.test_motion tools.tb_t98.test_protocol tools.tb_t98.test_secure_dds tools.tb_t98.test_gateway tools.tb_t98.test_ports tools.tb_t98.test_shutdown
```

以下原有测试还需本机 ROS 环境与 `local-runs/tbfinal16` 的历史记录。两组检查均不启动仿真。

```bash
bash net01/ros-python.sh -m unittest tools.tb_t98.test_thresholds tools.tb_t98.test_audit \
  tools.tb_t98.test_runtime tools.tb_t98.test_hq_safety tools.exp08.test_stop_barrier
```

定版时另核对接触时钟与独立底盘保护。在项目根目录执行以下命令。

```bash
PYTHONPATH=tools/exp02 python3 -B -m unittest test_analyze.TestDiagnostics.test_stamped_contact_after_clock_barrier
(
  set -e
  build_dir=$(mktemp -d)
  trap 'rm -f "$build_dir/test_motion_guard" && rmdir "$build_dir"' EXIT
  c++ -std=c++17 -Wall -Wextra -Werror tools/tb_t98/test_motion_guard.cpp -o "$build_dir/test_motion_guard"
  "$build_dir/test_motion_guard"
)
```

## 准备并运行

先核对[运行依赖](../../docs/LOCAL_ENVIRONMENT.md)和本机资源。以下示例从工作区进入项目物理路径。获得仿真任务授权后，用未占用的短任务名、登记的物理种子与新会话号替换环境变量。地图标识 `b1f1a2` 表示单车宽度瓶颈图的三车探索。

```bash
cd -P MARL_NS3
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m tools.tb_t98 --task "${TASK:?}" plan \
  --case b1f1a2 "${PHYSICS_SEED:?}" "${SESSION:?}"
```

核对 `local-runs/$TASK/plan.json` 的工单版本、地图、配置、种子与会话。以下命令会实际启动下一轮。

```bash
python3 -B -m tools.tb_t98 --task "${TASK:?}" run --limit 1
```

- `plan` 只建新目录、核验所选场景、编译接触记录与正常停机插件、为本工单编译底盘、SLAM 公共库、多车库和节点，并封存输入。共享 BASE 保持只读。可重复指定 `--case 标识 物理种子 会话号`。任务名以 `tb` 开头，全长 3–12 位，只用小写字母、数字和短横线。种子和会话号均取 1–4294967295。同一批次内标识、会话号各自唯一。
- 标识由[地图代码](../../results/tb-final/protocol.md#地图与种子)、序号 1–99 和固定后缀 `f1a2` 组成。定版入口拒绝其他组合或旧版清单。地图与原生种子沿用[十图工单](../tb_final/batch.py)。序号只用于区分工单，改变物理种子要改第二个参数。
- `run` 默认串行执行下一轮，`--limit N` 最多执行 N 轮。已有启动记录不会再次放行。异常时检查原始记录和进程退出状态，保留失败，不自动补跑。运行期间不并发启动其他仿真或读取活动录包。

## 核对结果

安全修订工单记录 `baseline=waffle-f1-a2-c0-safe-v2.3`、`stop_revision=t98-spin-exit-v1`。任务目录内的停机补丁检查 T98 请求、同一会话和同一控制器的退出证据。在下一拍仍等待分配回执时，只有确认控制器已停止派发且未超时，才撤销该等待。相应见证写入进度记录的 `retired`。提前停机没有撞上分配边界时该字段可为空。原时钟保护、车辆实际停稳、动作闭合与记录复制检查保持不变。

通信复核使用 [网关审计](gateway_audit.py)。在每个案例目录核对 `ros-delay-queue.json` 中的入队和释放、`network-gateway.json` 中的目的端交付与按车守护、`controller/consumer-trace.jsonl` 和 `controller/allocation-events.jsonl` 中的中央收件与使用。共享导航需另对照 `shared-navigation-map-publication.jsonl` 、`shared-navigation-relay-tbN.jsonl` 和 `robot-ports.json`。没有激活的阶段不能声称已验证交付。在 `audit/<标识>.json` 的 `gateway` 字段查各流帧数、三车路径使用、守护接受及图检查次数。`payload_bytes_by_flow` 只含载荷，`mr3_bytes_by_flow` 另计每帧 58 字节报头，两者都不含 TCP/IP 和无线开销。业务中断不会回退到 A0。

在 `local-runs/<任务名>/` 查看 `execution.jsonl` 的宿主状态、`progress.jsonl` 的逐轮判定和 `audit/<标识>.json` 的审核结果。覆盖用时在 `coverage.T95_s`、`coverage.T98_s`，未命中留空。满预算未达、无质量有效样本、启动失败和保护中断分列。新任务不统计 T90、末覆盖或 AUC。

[在线判定](runtime.py)和[离线审计](audit.py)共用[阈值逻辑](thresholds.py)，核对中央原始收件的序号、回调时钟与质量有效性。仿真参考真值不传入策略。原宿主可能把提前结束记为 `STOPPED_WITH_CLOSURE`，须另核对宿主退出码、实际自主时段、原始停止与归档证明、分配动作和接触记录，最终以 `observed_window_qualified` 为准。覆盖与行驶数据仍截到自主结束。新工单的双源接触监测延长至实际停稳，区间见 `contact.window_g`。两路监测资格独立报告，监测缺口不能解释为无接触。

明确复现历史[四图](../tb_compare/README.md)、[十图](../tb_final/README.md)或执行[固定通行专项](../../results/tb-passage/protocol.md)时，沿用原工单及其时长和统计口径。

## 首轮停机验证

以下是定版前的 T98 停机证据，沿用当时的入口。2026 年 12 月 17 日，[单车瓶颈图 b1f1a2](../../local-runs/tb98pilot/workorders/b1f1a2.json) 使用 F1 + A2 + C0。[中央收件记录](../../local-runs/tb98pilot/b1f1a2/t98-online.json)给出 T95 为 12.67 秒、T98 为 38.34 秒。再过 0.01 仿真秒即[结束自主](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15347)，比 120 秒上限少用 81.65 秒。三车在 [G60.20](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15885) 确认停稳，距自主起点 40.20 秒。全程 7 次分配、[8 个请求闭合](../../local-runs/tb98pilot/b1f1a2/result.json)，其中 6 个成功、2 个在途目标在收尾时取消。双源接触监测合格，未见非地面接触。[原始退出证明](../../local-runs/tb98pilot/post-exit/b1f1a2/proof.json)保留提前结束的事实。[独立审计](../../local-runs/tb98pilot/audit/b1f1a2.json)和[进度表](../../local-runs/tb98pilot/progress.jsonl)按新规则判为合格，不计入旧版 120 秒完整窗口或算法排名。

首次离线审计读取路径时[类型报错](../../local-runs/tb98pilot/b1f1a2.audit.log)。保留[源码快照](../../local-runs/tb98pilot/b1f1a2-src/tools/tb_t98/audit.py)，[本轮修正副本](../../local-runs/tb98pilot/audit_path_fix.py)只将场景和工单的读取路径转换为 `Path`，使用同一次实跑的归档[完成复核](../../local-runs/tb98pilot/b1f1a2.audit_path_fix.log)。
