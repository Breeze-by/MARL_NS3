# 三车探索的 ns-3.40 Wi-Fi 复核

[跟踪一条导航目标](../../results/tb-wifi/packet.html) · [抓包与重放证据](../../results/tb-wifi/proof/README.md) · [本机计划](../../local-runs/tbw22/plan.json) · [执行记录](../../local-runs/tbw22/execution.jsonl) · [独立补测](../../local-runs/tbw22/supplemental-execution.jsonl)

**先看业务帧何时到达，再看网关何时放行，最后看中央和车辆何时行动。** [上一批](../../results/tb-comm-stable/README.md)在应用层指定单程等待、抖动或周期消息丢弃。本批关闭这三项干预，让原生 TCP、同频竞争和无线接收结果决定交付时间。

**当前新无线工单采用分步插值入网、按连接独立放行、3 仿真秒预热。** 发布版默认 D0 不变。复核历史批次时按原工单选择实现，三版的结果分别统计。

| 记录与源码 | 入网时刻 | 放行顺序 | 原生预热 |
| --- | --- | --- | --- |
| [tbw22 四组历史对照](../../results/tb-wifi/README.md) · `9a8ab22` | 捕获时读到的 R92 刻度 | 全局 FIFO | 2 仿真秒 |
| [tbwi23 三轮在线验证](../../local-runs/tbwi23/) · `878ed03` | [相邻时钟锚点插值](#在线入网时间) | 全局 FIFO | 2 仿真秒 |
| [tbwf23 当前构建](../../local-runs/tbwf23/) | `r92-interval-v1` | `channel-fifo-v1` | 3 仿真秒 |

## tbw22 历史配对规则

宽门房间、交叉走廊各 10 个种子。同一场景的地图、起点、物理种子、Waffle v2.3 规划与导航、5 仿真秒分配周期相同。[串行器](../../local-runs/tbw22/serial.py)按下表顺序运行。工程故障经复核后单列补测，原记录保留。正常未达、保护中断和质量缺测不补。

| 位置 | 入口与条件 | 业务路径及 G20 起的干预 |
| --- | --- | --- |
| 1–20 | [`tools.tb_stable`](../tb_stable/README.md) · `d0` | 宿主回环 TCP，无额外等待 |
| 21–40 | [`tools.tb_wifi`](__main__.py) · `good` | 三车共享 Wi-Fi，无额外竞争流 |
| 41–60 | `poor` | 同频站向接入点发 UDP，每 80 微秒 1,200 字节，提供负载 120 Mbit/s |
| 61–80 | `weak` | 接入点与三车双向各增加 16 dB 损耗，无额外竞争流 |

## 业务字节走哪条路

无线入口沿用 D0 的零等待调度和原时钟、模型控制进程。后者使用 `network_seed`，业务计数应为零。工单的 `tb_wifi` 和 `network.business_backend=MR3_NS3_TCP_WIFI` 标识实际业务路径。

中央或车端 ROS 2 → [R92 网关](transport.py)封装 MR3 → [本地进程间通道](radio.py) → [原生 wifi-link](wifi-link.cc) 的 TCP/IP、802.11ac、对端 TCP → 网关按序放行 → 目的 ROS 2 域。只有从对端套接字收齐并核对的字节才能转发。无线进程用 `physics_seed`、Run 1。

- 中央与接入点 AP 同址，坐标为 (0, 0, 1.5) 米，地址为 `10.22.0.1`。三车依次用 `.2` 至 `.4`，每车一条双向 TCP Cubic 连接，AP 端口 21001–21003 对应车端 22001–22003。监督流 89、95 走仿真 AP 本地回环 21000 → 22000，单列且不计入无线业务。
- 同频站 `.5` 位于 (1.5, −1.5, 1) 米，目的 UDP 端口 23000。第 i 辆车预关联时位于 (i, 0, 0.15) 米，正式步进从场景起点转到 Gazebo 最新位置，天线高 0.15 米。位置真值仅供传播计算，不输入决策。
- 信道 42，5.21 GHz、80 MHz、单流固定 VHT MCS 7、保护间隔 800 ns、发射功率 16 dBm。Yans 信道采用恒速传播、对数距离损耗（1 米 46.785 dB，指数 2）和 Nist 误码模型。未模拟墙体遮挡、频率选择性衰落或自适应速率。参见 ns-3.40 [模型设计](https://github.com/nsnam/ns-3-dev-git/blob/ns-3.40/src/wifi/doc/source/wifi-design.rst)和[测试范围](https://github.com/nsnam/ns-3-dev-git/blob/ns-3.40/src/wifi/doc/source/wifi-testing.rst)。

## 时钟、到达与收尾

当前原生进程先用 3 仿真秒完成关联与建连，随后按 R92 时钟分批推进。正常运行时 G = ns-3 秒数 − 3，读取历史抓包须按该轮 `wifi/summary.json` 的 `offset_ns` 扣除预热。G20 开始自主，中央合格地图首次达到 95% 只计时，98% 触发收尾，最迟 G140 结束。沿用[通信保护门限](../tb_comm/README.md)、无目标停车、接触与急停保护。收尾时可单独推进无线时钟排空在途帧，不延长探索。需核实停稳、动作闭合、队列清空和进程正常退出。

| 逐帧指标 | 从网关捕获到何处 |
| --- | --- |
| `capture_to_tcp` | 仿真 TCP 接收端收齐完整 MR3 帧，含写入前等待 |
| `capture_to_release` | 网关放行给发布路径，另含批次返回、轮询和该版本的 FIFO 等待。应用接纳与回执另计 |

各指标只统计起止都在 `[G20, 自主结束)` 的帧。迟到单列。D0 无独立无线 TCP 到达时刻。无线统计截至最后一个完整的 10 毫秒区间。各节点发射时长可能重叠，不能直接当作信道忙时比例。

**独立放行。** [网关](transport.py)分别对连接 1、2、3 和监督连接 0 保序。同一辆车的上下行仍按捕获顺序放行，某车的队首未收齐时，其他连接可以先交付。全局帧号标识捕获次序。审计按实际交付顺序检查放行与接收时间、连接内序号及 Action 到达顺序，再通过帧号匹配原始字节、主题发布、掩码与回执。

**x3 启动边界。** [独立预检](../../local-runs/tbwdev22/warmup/all.csv)中种子 1046384817 在三种无线条件下均卡在建连，尚未施加干预。[预热跟踪](../../local-runs/tbwdev22/warmup/six-x3/trace.csv)显示原生时钟 1.008053 秒 AP 广播询问 `10.22.0.4`，第三站正解码其他前导，丢弃该 ARP 请求（原因 8）。2.000002 秒重新询问后，[双方连接](../../local-runs/tbwdev22/warmup/six-x3/worker.log)分别于 2.004789 和 2.005042 秒成立。独立延至 6 秒的预检通过，未发送业务帧。`tbw22` 保留原有 2 秒启动失败。[当前三档预检](../../local-runs/tbwf23/warmup/)统一用 3 秒，仍要求四条 TCP 连接和所有站点关联均成功。

## 如何复核

在项目根目录执行。以下命令只读取结果或输出计划，不建单、不启动机器人。前两条只依赖仓库样本，其余需要对应的本机工单或归档。

```bash
python3 -B results/tb-wifi/proof/verify.py
/usr/bin/python3 -B -m tools.tb_wifi.design historical
python3 -B -m tools.tb_wifi.report
/usr/bin/python3 -B -m tools.tb_sync.check_online
/usr/bin/python3 -B -m tools.tb_wifi.blocking
```

- `verify.py` 从精简抓包复核导航目标。`design historical` 重算[删失分析](../../results/tb-wifi/censored.csv)，`report` 重算原始 `tbw22` 报告，两者均将首次和含有效补测的样本分开。
- [check_online](../tb_sync/check_online.py)先按地图和条件比较 56 轮历史重放的两种时间映射，再核对 `tbwi2301–03` 的锚点、逐帧入网时刻和原生记录。可在命令后附已完成的在线工单名替换默认三轮。整体两倍宿主时间缩放和逐步延后右锚点用于分析敏感性，未施加真实宿主负载。
- [blocking](blocking.py)固定 `tbwi2301–03` 的真实收件批次，比较每帧截至当时的全局最大收件步与同连接最大收件步。差值衡量旧全局 FIFO 引入的额外等待。实际放行与轮询另计，不能将差值直接解释成任务节省时间。

**当前构建。** 本机已有 `local-runs/tbwf23/native/wifi-link` 时直接使用。首次在具备项目依赖的环境中执行 `bash tools/tb_wifi/build.sh`，以 C++17 编译并随附 13 个 ns-3.40 动态库。指定新输出目录可另行复建，在线入口仍绑定上述默认路径。保留 `local-runs/tbwdev22/native/wifi-link` 及依赖供旧两版和历史重放使用。不要覆盖已绑定的产物。

每轮 `wifi/worker.json` 记录实际加载映射，[审计](audit.py)核对 `mobility.csv`、`txrx.csv`、网关队列与退出记录。[空口核验](evidence.py)将 G24.95–26.50 的抓包、事件与应用记录关联到 `comm-audit/ID.json` 的 `evidence.air`。[汇总口径](report.py)区分原批和含补测样本。

[台架校准](calibrate.py)用等长合成数据扫描负载和衰减。[真实片段重放](../../results/tb-wifi/proof/replay.csv)则固定先导的 1,094 帧业务字节、位置与时序，重新建连。[断链试验](../../results/tb-wifi/proof/outage.json)额外衰减 160 dB，抓包窗内 10 次数据发射均未收到，G28 恢复后全部收齐。重放只检查网络机制，不驱动机器人或重算达标用时。

## 在线入网时间

网关仍按 R92 的仿真时钟分批推进，通常每 10 仿真毫秒一步。网关在同一 R92 节点记录时钟跳变，将仿真时刻和宿主单调时钟成对写入 `wifi/anchors.csv`。每帧原始记录保存在 `ros-delay-queue.json`。

| 时刻 | 含义 |
| --- | --- |
| `capture_sim_ns` | 捕获时读到的 R92 仿真时钟，同一步内可有多帧相同 |
| `capture_monotonic_ns` | 网关实际捕获该帧时的宿主单调时钟 |
| `wifi_admit_ns` | 换算后提交给 ns-3 的仿真入网时刻，对应 `wifi/txrx.csv` 的 `capture_ns` |
| `wifi_rx_ns`、`release_sim_ns` | 仿真 TCP 收齐整帧、网关按序放行的两个时刻 |

设相邻两次实收时钟为 `(G0, M0)` 和 `(G1, M1)`，帧在单调时刻 `M` 被捕获，读到的仿真时钟为 `G0`。网关等到第二个时钟到达，再用 `G0 + ⌊(M−M0) × (G1−G0) / (M1−M0)⌋` 估算入网时刻，上限为 `G1−1` 纳秒。跳拍时使用两个实收时钟的完整跨度。捕获时刻相同的帧仍可同时入网，无固定倍率、车辆偏移或强制最小间隔。

例如相邻两次更新相隔 10 仿真毫秒，网关在这段宿主时间的四分之一处捕获一帧，入网时刻就比 `G0` 晚 2.5 仿真毫秒。这段差值反映帧在步内的位置。测量网络耗时应从 `wifi_admit_ns` 算起，分别看 `admit_to_tcp_s` 和 `admit_to_release_s`。从 `capture_sim_ns` 算起的统计还包含这段步内差值。

正常帧标记为 `wifi_admit_kind=interval`。仅限收尾排空时，若尚无右侧时钟或无线进程已推进到原捕获时刻之后，取原捕获时刻与无线进程当前时刻中较晚者，单独标记为 `drain`。排空不延长自主窗口。

在项目根目录可用以下命令复核在线入网逻辑。测试在隔离环境中运行真实 SROS2 和原生 ns-3 无线链路，不启动机器人。

```bash
/usr/bin/python3 -B -m unittest -v tools.tb_wifi.test_transport tools.tb_wifi.test_design
```

实跑后查看工单目录下 `comm-audit/<case>.json` 的 `evidence`。其中 `admission` 汇总时钟锚点、按区间换算及收尾排空的帧数。`coincidences` 比较同一批业务帧中，多个发送端在同一时刻捕获或入网的帧占比，同刻入网不代表空口发生碰撞。`admit_to_tcp_s` 给出从入网到对端 TCP 收齐整帧的耗时分布，单位为仿真秒。

## 新对照的顺序与删失分析

在项目根目录运行以下命令，仅向标准输出打印工单参数。

```bash
/usr/bin/python3 -B -m tools.tb_wifi.design schedule
```

[设计脚本](design.py)以随机种子 `20261223` 打乱区组顺序。宽门房间 w、交叉走廊 x 使用 `tbw22` 前四组物理种子，含 x3。错位房间 o、单车瓶颈 b 使用 [tb-final](../../results/tb-final/pairs.csv) 的四组种子。每个地图和种子组成一个区组，组内固定起点、导航、安全设置与 5 仿真秒分配周期。每张图用 Williams 方阵平衡四种条件出现的位置及紧邻先后关系。主对照 `primary` 共 64 个位置。另在每张图抽一个区组，独立重复 D0 和 good 共 8 次，`repeat` 只估计同条件波动，不能填补主对照失败或计作新增种子。

[历史删失表](../../results/tb-wifi/censored.csv)逐项比较同区组的实验条件与对照条件。工程失败、质量缺测和保护中断按各自计划位置分列。达标率与右删失数只基于双方都合格的配对。唯一删失点为完整预算 120 仿真秒，因此截至 120 秒的限制平均时间差 `delta_rmst_120_s` 可直接对每对的未达标时长积分作差再平均。已达标轮积分到 T98，满窗未达轮积分至预算末，原 T98 始终留空。正值表示实验组在预算内平均等待更久。历史按条件分阶段执行的时段混杂仍然存在。

## 当前版本单轮运行

以下命令用宽门房间第一组的种子运行当前在线版本，计划中应有 `tb_wifi.admission=r92-interval-v1`、`tb_wifi.release=channel-fifo-v1` 和 `tb_wifi.offset_ns=3000000000`。核对历史 `tbw22` 的入网逻辑请查看[当时的源码快照](../../local-runs/tbw2221/w1f1a2-src/tools/tb_wifi/)。

获准后先按共享主机规则核对资源，再在项目根目录设置未使用的 `TASK` 和 `SESSION`。三种无线条件分别选 `good`、`poor`、`weak`。纯网关对照改用 `tools.tb_stable` 和 `d0`，保持地图和物理种子相同。第一条命令只建单，第二条实际启动仿真。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ARM=good
/usr/bin/python3 -B -m tools.tb_wifi --task "${TASK:?}" --arm "$ARM" plan \
  --case w1f1a2 58738542 "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_wifi --task "$TASK" --arm "$ARM" run
```

## 无线恶化边界研究

[研究记录和复核命令](../../results/tb-wifi/wireless-limit.md)包括固定轨迹重放、短时断链和交叉走廊闭环。单轮入口沿用上述命令，`--arm` 另接受 [ONLINE_VARIANTS](radio.py) 中登记的固定额外损耗或竞争负载，例如 `attenuation:22` 和 `load:240`。单位分别为 dB 和 Mbit/s，自 G20 起生效。保持原始 `good`、`poor`、`weak` 对照独立。新档位未加入原四组计划。

[固定业务重放](threshold.py)的 `run`、`boundary`、`seeds`、`full` 分别产生初扫、补充档、额外无线种子和原始完整轨迹数据。[短断链](outage.py)的 `run` 构建独立程序并运行初扫，`boundary` 补充 0.65、0.70、0.75 秒。[停机前缀复现](incident.py)的 `run` 对照 23、22 和 0 dB。这些运行命令仅用于新的空输出目录，复核已有结果用研究记录中的汇总命令。独立重放不会调用 ROS、Gazebo 或改动车端保护。
