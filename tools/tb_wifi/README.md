# 三车探索的 ns-3.40 Wi-Fi 复核

[跟踪一条导航目标](../../results/tb-wifi/packet.html) · [抓包与重放证据](../../results/tb-wifi/proof/README.md) · [本机计划](../../local-runs/tbw22/plan.json) · [执行记录](../../local-runs/tbw22/execution.jsonl) · [独立补测](../../local-runs/tbw22/supplemental-execution.jsonl)

**先看业务帧何时到达，再看网关何时放行，最后看中央和车辆何时行动。** [上一批](../../results/tb-comm-stable/README.md)在应用层指定单程等待、抖动或周期消息丢弃。本批关闭这三项干预，让原生 TCP、同频竞争和无线接收结果决定交付时间。

下表和[历史报告](../../results/tb-wifi/README.md)对应 `tbw22`，当时直接用网关读到的 R92 时钟作为入网时刻。**新工单默认使用 `r92-interval-v1`**，按网关实际观测的帧间隔细分入网时刻，详见[在线入网时间](#在线入网时间)。

## 四组如何配对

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

原生进程先用 2 仿真秒完成关联与建连，随后按 R92 时钟分批推进，正常运行时 G = ns-3 秒数 − 2。G20 开始自主，中央合格地图首次达到 95% 只计时，98% 触发收尾，最迟 G140 结束。沿用[通信保护门限](../tb_comm/README.md)、无目标停车、接触与急停保护。收尾时可单独推进无线时钟排空在途帧，不延长探索。需核实停稳、动作闭合、队列清空和进程正常退出。

| 逐帧指标 | 从网关捕获到何处 |
| --- | --- |
| `capture_to_tcp` | 仿真 TCP 接收端收齐完整 MR3 帧，含写入前等待 |
| `capture_to_release` | 网关放行给发布路径，另含批次返回、轮询和全局 FIFO 等待。应用接纳与回执另计 |

各指标只统计起止都在 `[G20, 自主结束)` 的帧。迟到单列。不同连接可并发传输，但前序帧迟到会挡住已收齐的后续帧。D0 无独立无线 TCP 到达时刻。无线统计截至最后一个完整的 10 毫秒区间。各节点发射时长可能重叠，不能直接当作信道忙时比例。

**x3 启动边界。** [独立预检](../../local-runs/tbwdev22/warmup/all.csv)中种子 1046384817 在三种无线条件下均卡在建连，尚未施加干预。[预热跟踪](../../local-runs/tbwdev22/warmup/six-x3/trace.csv)显示原生时钟 1.008053 秒 AP 广播询问 `10.22.0.4`，第三站正解码其他前导，丢弃该 ARP 请求（原因 8）。2.000002 秒重新询问后，[双方连接](../../local-runs/tbwdev22/warmup/six-x3/worker.log)分别于 2.004789 和 2.005042 秒成立。独立延至 6 秒的预检通过，未发送业务帧。正式批次仍用 2 秒，保留启动失败。

## 如何复核

在项目根目录执行。第一条仅需仓库样本，第二条需本机批次已结束且原始工单可读。两条均只读。

```bash
python3 -B results/tb-wifi/proof/verify.py
python3 -B -m tools.tb_wifi.report
```

[构建脚本](build.sh)以 C++17 编译并随附 13 个 ns-3.40 动态库。复建需指定新输出目录。正式计划绑定源码、`local-runs/tbwdev22/native/wifi-link` 和各库。每轮 `wifi/worker.json` 记录实际加载映射，[审计](audit.py)核对 `mobility.csv`、`txrx.csv`、网关队列与退出记录。[空口核验](evidence.py)将 G24.95–26.50 的抓包、事件与应用记录关联到 `comm-audit/ID.json` 的 `evidence.air`。[汇总口径](report.py)区分原批和含补测样本。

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
/usr/bin/python3 -B -m unittest -v tools.tb_wifi.test_transport
```

实跑后查看工单目录下 `comm-audit/<case>.json` 的 `evidence`。其中 `admission` 汇总时钟锚点、按区间换算及收尾排空的帧数。`coincidences` 比较同一批业务帧中，多个发送端在同一时刻捕获或入网的帧占比，同刻入网不代表空口发生碰撞。`admit_to_tcp_s` 给出从入网到对端 TCP 收齐整帧的耗时分布，单位为仿真秒。

## 当前版本单轮运行

以下命令用宽门房间第一组的种子运行当前在线版本，计划中应有 `tb_wifi.admission=r92-interval-v1`。核对历史 `tbw22` 的入网逻辑请查看[当时的源码快照](../../local-runs/tbw2221/w1f1a2-src/tools/tb_wifi/)。

获准后先按共享主机规则核对资源，再在项目根目录设置未使用的 `TASK` 和 `SESSION`。三种无线条件分别选 `good`、`poor`、`weak`。纯网关对照改用 `tools.tb_stable` 和 `d0`，保持地图和物理种子相同。第一条命令只建单，第二条实际启动仿真。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ARM=good
/usr/bin/python3 -B -m tools.tb_wifi --task "${TASK:?}" --arm "$ARM" plan \
  --case w1f1a2 58738542 "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_wifi --task "$TASK" --arm "$ARM" run
```
