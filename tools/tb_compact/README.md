# Waffle v3 单 AP 逐帧无损压缩

本入口只用于 Gazebo、ROS 2 与 ns-3.40 联合仿真。沿用 [最后实收观测模式](../tb_hold/README.md)、F1 + A2 + C0、5 仿真秒派单、R92 步内入网、3 仿真秒预热和每车独立 FIFO。保留原有目标接纳、动作闭合、进展检查、接触监测及停机规则。中央覆盖从 G20 计时，T95 只记录，T98 请求正常停机，最迟 G140 结束探索。

## 哪些消息经过压缩

[原始业务量](../../results/tb-traffic/flows.csv)取自上一批单 AP 的 25 个合格窗口。按自主期入网的业务 MR3 字节合并，以下四类占 92.62%。其余流保持原帧，包括动态 TF、动作反馈及独立监督副本。

| 方向 | 内容 | 流号 | 用途 |
| --- | --- | --- | --- |
| 上行 | 本地 SLAM 地图 | 21、41、61 | 中央融合、前沿检测与本车目标可行性检查 |
| 上行 | 本地代价图 | 25、45、65 | 结合源时刻 TF 检查路线起点能否接通 |
| 下行 | 绑定同伴状态的禁行掩码 | 30、50、70 | 车端避障与运动许可 |
| 下行 | 分车共享导航图 | 33、53、73 | 共享导航激活后给各车规划路线 |

[编解码](codec.py)对每个 MR3 载荷独立使用 zlib level 1，掩码连同绑定元数据整体处理，不依赖前帧。压缩结果加一个字节的 `FF` 标记后仍短于原载荷时才使用，并更新 58 字节报头末尾的长度字段。原始地图 CDR 和掩码封装不能以该标记开头。解码按 MR3 的 4 MiB 上限限制输出，拒绝截断、尾随数据和非法长度。

[网关](gateway.py)在提交给原生无线进程前编码。接收端只解码模拟 TCP 实际收齐的字节。原始业务帧与还原帧的完整 MR3 长度和指纹须相符，才能交给原有目的端处理。位置、时间戳、源标识、目标 UUID 和 ROS 内容均保留。编码和解码在宿主程序执行，没有人为指定计算耗时，也没有注入额外等待、抖动或应用丢帧。

## 建单与执行

从项目物理根目录运行。先按共享主机规则核对资源。每次实际启动使用独立工单名和会话号，比较双方固定地图、起点、种子、通信条件和导航配置。`ARM` 仅取 `good` 或 `load:240`。后者是同频竞争站的提供负载，单位为 Mbit/s。该入口不接受 `--map-delay-s`。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -B -m tools.tb_compact --task "${TASK:?}" --arm "${ARM:?}" plan \
  --case "${CASE:?}" "${SEED:?}" "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_compact --task "$TASK" --arm "$ARM" run
```

`plan.json` 与 `ready/<ID>.json` 的 `tb_compact` 绑定协议标识 `mr3-grid-zlib-v1`、流号、级别、标记和报头长度。源文件与工单其余输入一并封存。正式批次的[排程](../../local-runs/tbcp25/schedule.csv)和[执行记录](../../local-runs/tbcp25/execution.jsonl)保存在本机，失败原判保留，补测不覆盖原件。

## 审计和统计口径

[通信核验](audit.py)沿用原生进程、连接、入网、时钟、逐帧收件、PCAP、动作与网关发布证据。先核对实际线长和线上指纹，再核对解码后的长度与逻辑指纹。下表中的 MR3 字节包含报头，不含 TCP/IP 或无线重传开销。

| 原始记录或字段 | 统计对象 |
| --- | --- |
| `wifi/txrx.csv` 的 `bytes`，`ros-delay-queue.json` 的 `tcp_bytes` | 当前帧实际交给原生 TCP 的 MR3 字节。队列的 `tx_mr3_sha256`、`rx_mr3_sha256`、`mr3_crc32` 均对应实际线上的帧 |
| 队列的 `bytes`、`rx_cdr_sha256` | 原始载荷长度与还原后的载荷指纹。掩码载荷包括其绑定封装 |
| 12 个候选流的附加字段 | `logical_mr3_bytes`、`logical_tx_mr3_sha256`、`logical_rx_mr3_sha256` 对应原始和还原的整帧。`wire_body_sha256` 只对应线上载荷，`compressed` 标明是否缩短 |
| `audit/<ID>.json` 的 `gateway` | 全程含预热、监督及收尾。实际 MR3 与载荷为 `mr3_bytes_by_flow`、`wire_payload_bytes_by_flow`，逻辑 MR3 与载荷为 `logical_mr3_bytes_by_flow`、`payload_bytes_by_flow` |
| `comm-audit/<ID>.json` 的 `evidence.compact` | 以原生入网时刻 `wifi_admit_ns`（对应 `txrx.csv.capture_ns`）落在 [G20, 自主结束) 为准，仅通道 1–3。包含跨窗收齐的入网帧。`raw_mr3_bytes` 与 `wire_mr3_bytes` 是同一批业务压缩前后的大小，`business_frames` 为总帧数，`checked_frames` 为 12 个候选流的帧数，`compressed_frames` 为其中实际缩短的帧数 |
| `evidence.air.wire_load` | 沿用原网关粗粒度捕获时钟 `capture_sim_ns`，记录实际 MR3 字节，单列监督。与按入网时刻筛选的窗口可能略有边界差异 |

同一工单的逻辑字节和实际字节可以直接计算节省量。两次独立闭环的消息数量、活动时长和轨迹可能不同，不能直接用两轮总量之差计算压缩率。估计运动影响需按共同时间窗比较，完整未达、保护及工程失败分别处理。

## 离线核验

以下操作不启动机器人。第一条覆盖候选流和未改动流、原帧保留、解码不一致与 FIFO 长度审计。第二条按旧版单 AP 合格窗口重新生成[原始逐流表](../../results/tb-traffic/flows.csv)和[逐窗表](../../results/tb-traffic/windows.csv)，读取已保存的原生收件账本。

```bash
/usr/bin/python3 -B -m unittest tools.tb_compact.test_gateway
/usr/bin/python3 -B -m tools.tb_hold.traffic
```
