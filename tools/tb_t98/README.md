# Waffle 导航底座 v3.0.0

[v3 工单模板](../../inputs/navigation-stage-v3/template.json)仅保留建单输入，初始执行权限关闭。新工单使用 `tools.tb_t98.baseline`。固定 **F1 双波前检测、A2 效用衰减分配、C0 路线准入与任务保持**，新工单采用 **D0 本地网关**。原发布标签和已有 `tbv3val19` 记录对应 `A0` 同域直连。本版不加载通行预约算法。旧的 `tools.tb_t98.batch` 保留供历史复现。

[隔离通信定版](../../docs/releases/stage-v3-communication-v1.0.0.md) · [导航定版](../../docs/releases/navigation-stage-v3.0.0.md) · [入口源码](baseline.py) · [本机环境](../../docs/LOCAL_ENVIRONMENT.md)

新任务只记录中央首次通过地图质量检查且正确覆盖达到 95% 和 98% 的仿真用时。**T95 只记时，T98 触发正常收尾。** 同一张图可同时命中两项。自主从 G20 开始，未达 T98 时最迟在 G140 结束探索，安全保护随时优先。停稳和动作闭合另行核验。

独立评价器按中央实际收到的每张 `/merge_map` 判定，达到 T98 无需等到下一个分配点。中央每 5 仿真秒统一检查任务，忙车保持（KEEP），仅为空闲车选点或等待（WAIT），各车 Nav2 持续执行。

## 新工单怎样隔离业务

[逐项通信清单](../../docs/WAFFLE_V3_COMMUNICATION.html#gateway)按三台机器人和一个中央控制端列出配置、数据来源、方向和流编号。新入口写入 `tb_t98.transport=gateway-isolated-v2`。旧框架中的 `A1` 表示跨域本地代理，`ros_delay.condition=D0` 指不额外持留。运行需要 `direct_reference=false`，不允许直连回退。实际网络时延、丢包和吞吐均未由这项设置模拟。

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

检查 `audit/<标识>.json` 的 `gateway.continuity`。先做全程匹配，再按源时刻分为预热、自主区间 [G20, 实际结束) 和收尾。缺失的禁行图序号分别见 `masks.tbN.missing_gateway` 和 `missing_bridge`，预热期未就绪的正常拒绝单列。反馈按端口发布与网关捕获的有序载荷逐条匹配。共享图按来源与出现次数匹配，上行地图、里程计与 TF 以独立观察器实际取到的消息为参照。网关入队后另核对协议帧和交付。端口发布成功不能单独证明 Nav2 已使用该帧。

三个车域的端口每 0.5 宿主秒分别检查本域话题和服务。若发现越界端点或独占下行话题出现异常发布者，保留第一次异常并触发监督保护。连续性审核失败或子进程异常退出时保留原始记录和可核对的运行指标，不将该轮列为合格。

网关正常关闭并写入本会话的退出凭据后，启动器按车组织进程退出。不同车辆可以同时收尾，同一车域按实际退出事件逐项关闭，最后关闭车端网关端口。原有超时升级与异常退出记录保留。可以在 `launch.log` 搜索 `Waffle shutdown` 确认这一分支是否生效。启动不完整或缺少正常关闭凭据时沿用原退出流程。

## 查看参数

从项目根目录运行以下命令。它不会创建任务目录或启动 Gazebo。

```bash
python3 -B -m tools.tb_t98.baseline --help
```

### 离线验证

从项目物理根目录（在工作区执行 `cd -P MARL_NS3`）运行建单测试和网关断链测试。两组测试都依赖本机 BASE 根环境、bwrap 和 ROS 2 Humble 的 SROS2 组件。后者在隔离的本机 ROS 环境中创建五个受保护的 ROS 域与测试端点，阻止网关转发后检查对端收件，再恢复交付。不启动 Gazebo、ns-3 或实际机器人。

```bash
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest -v tools.tb_t98.test_baseline tools.tb_t98.test_protocol tools.tb_t98.test_secure_dds tools.tb_t98.test_gateway tools.tb_t98.test_ports tools.tb_t98.test_shutdown
```

以下原有测试还需本机 ROS 环境与 `local-runs/tbfinal16` 的历史记录。两组检查均不启动仿真。

```bash
bash net01/ros-python.sh -m unittest tools.tb_t98.test_thresholds tools.tb_t98.test_audit \
  tools.tb_t98.test_runtime tools.exp08.test_stop_barrier
```

## 准备并运行

先核对[运行依赖](../../docs/LOCAL_ENVIRONMENT.md)和本机资源。以下示例从工作区进入项目物理路径。获得仿真任务授权后，用未占用的短任务名、登记的物理种子与新会话号替换环境变量。地图标识 `b1f1a2` 表示单车宽度瓶颈图的三车探索。

```bash
cd -P MARL_NS3
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m tools.tb_t98.baseline --task "${TASK:?}" plan \
  --case b1f1a2 "${PHYSICS_SEED:?}" "${SESSION:?}"
```

核对 `local-runs/$TASK/plan.json` 的工单版本、地图、配置、种子与会话。以下命令会实际启动下一轮。

```bash
python3 -B -m tools.tb_t98.baseline --task "${TASK:?}" run --limit 1
```

- `plan` 只建新目录、核验所选场景、构建接触观察器、成对编译本工单的 SLAM 节点与库，并封存输入。共享 BASE 保持只读。可重复指定 `--case 标识 物理种子 会话号`。任务名以 `tb` 开头，全长 3–12 位，只用小写字母、数字和短横线。种子和会话号均取 1–4294967295。同一批次内标识、会话号各自唯一。
- 标识由[地图代码](../../results/tb-final/protocol.md#地图与种子)、序号 1–99 和固定后缀 `f1a2` 组成。定版入口拒绝其他组合或旧版清单。地图与原生种子沿用[十图工单](../tb_final/batch.py)。序号只用于区分工单，改变物理种子要改第二个参数。
- `run` 默认串行执行下一轮，`--limit N` 最多执行 N 轮。已有启动记录不会再次放行。异常时检查原始记录和进程退出状态，保留失败，不自动补跑。运行期间不并发启动其他仿真或读取活动录包。

## 核对结果

定版工单记录 `baseline=waffle-f1-a2-c0-v1`、`stop_revision=t98-spin-exit-v1`。任务目录内的停机补丁检查 T98 请求、同一会话和同一控制器的退出证据。在下一拍仍等待分配回执时，只有确认控制器已停止派发且未超时，才撤销该等待。相应见证写入进度记录的 `retired`。提前停机没有撞上分配边界时该字段可为空。原时钟保护、车辆实际停稳、动作闭合与记录复制检查保持不变。

通信复核使用 [网关审计](gateway_audit.py)。在每个案例目录核对 `ros-delay-queue.json` 中的入队和释放、`network-gateway.json` 中的目的端交付与按车守护、`controller/consumer-trace.jsonl` 和 `controller/allocation-events.jsonl` 中的中央收件与使用。共享导航需另对照 `shared-navigation-map-publication.jsonl` 、`shared-navigation-relay-tbN.jsonl` 和 `robot-ports.json`。没有激活的阶段不能声称已验证交付。在 `audit/<标识>.json` 的 `gateway` 字段查各流帧数、三车路径使用、守护接受及图检查次数。`payload_bytes_by_flow` 只含载荷，`mr3_bytes_by_flow` 另计每帧 58 字节报头，两者都不含 TCP/IP 和无线开销。业务中断不会回退到 A0。

在 `local-runs/<任务名>/` 查看 `execution.jsonl` 的宿主状态、`progress.jsonl` 的逐轮判定和 `audit/<标识>.json` 的审核结果。覆盖用时在 `coverage.T95_s`、`coverage.T98_s`，未命中留空。满预算未达、无质量有效样本、启动失败和保护中断分列。新任务不统计 T90、末覆盖或 AUC。

[在线判定](runtime.py)和[离线审计](audit.py)共用[阈值逻辑](thresholds.py)，核对中央原始收件的序号、回调时钟与质量有效性。仿真参考真值不传入策略。原宿主可能把提前结束记为 `STOPPED_WITH_CLOSURE`，须另核对宿主退出码、实际自主时段、原始停止与归档证明、分配动作和接触记录，最终以 `observed_window_qualified` 为准。两路接触监测资格独立报告，监测缺口不能解释为无接触。

明确复现历史[四图](../tb_compare/README.md)、[十图](../tb_final/README.md)或执行[固定通行专项](../../results/tb-passage/protocol.md)时，沿用原工单及其时长和统计口径。

## 首轮停机验证

以下是定版前的 T98 停机证据，沿用当时的入口。2026 年 12 月 17 日，[单车瓶颈图 b1f1a2](../../local-runs/tb98pilot/workorders/b1f1a2.json) 使用 F1 + A2 + C0。[中央收件记录](../../local-runs/tb98pilot/b1f1a2/t98-online.json)给出 T95 为 12.67 秒、T98 为 38.34 秒。再过 0.01 仿真秒即[结束自主](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15347)，比 120 秒上限少用 81.65 秒。三车在 [G60.20](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15885) 确认停稳，距自主起点 40.20 秒。全程 7 次分配、[8 个请求闭合](../../local-runs/tb98pilot/b1f1a2/result.json)，其中 6 个成功、2 个在途目标在收尾时取消。双源接触监测合格，未见非地面接触。[原始退出证明](../../local-runs/tb98pilot/post-exit/b1f1a2/proof.json)保留提前结束的事实。[独立审计](../../local-runs/tb98pilot/audit/b1f1a2.json)和[进度表](../../local-runs/tb98pilot/progress.jsonl)按新规则判为合格，不计入旧版 120 秒完整窗口或算法排名。

首次离线审计读取路径时[类型报错](../../local-runs/tb98pilot/b1f1a2.audit.log)。保留[源码快照](../../local-runs/tb98pilot/b1f1a2-src/tools/tb_t98/audit.py)，[本轮修正副本](../../local-runs/tb98pilot/audit_path_fix.py)只将场景和工单的读取路径转换为 `Path`，使用同一次实跑的归档[完成复核](../../local-runs/tb98pilot/b1f1a2.audit_path_fix.log)。
