# 双接入点下的三车 Wi-Fi 切换

本入口复用 [最后实收观测模式](../tb_hold/README.md)。AP0 在 (0, 0, 1.5) 米，AP4 在 (3, 0, 1.5) 米。两者使用同一个 SSID 和 5 GHz 信道，BSSID 不同。两端的学习网桥通过 1 Gbit/s、2 微秒传输时延的 CSMA 链路相连。中央 IP 在 AP0 的网桥上，三条原生 TCP 连接保持不变。没有竞争站，也不手工延迟或丢弃业务。

两组最初均对 AP4 与三车之间的链路施加 160 dB 双向额外损耗，G27 解除。之后 `dual` 保留 AP0，`roam` 在 G27、G32、G37 依次对 AP0 与一、二、三号车的链路施加 160 dB 双向遮挡，直至结束。由 ns-3 的车端 MAC 监测信标、扫描和关联。比较包含原链路遮挡、重新关联、后续传播路径和 TCP 恢复的共同影响。

## 仿真与复核

从项目物理根目录执行。先检查共享主机资源，按批次串行运行。每个工单用独立任务名和会话号，同一对的地图、起点、种子和导航配置保持一致。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -B -m tools.tb_roam --task "${TASK:?}" --arm "${ARM:?}" plan \
  --case "${CASE:?}" "${SEED:?}" "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_roam --task "$TASK" --arm "$ARM" run
```

`ARM` 取 `dual` 或 `roam`。只在独立构建尚不存在时执行 `/usr/bin/python3 -B -m tools.tb_roam.build`，产物位于 `local-runs/tbroam25dev/v2/`。本机的 `tbrm25plan` 仅验证建单，未启动 Gazebo。

原有端到端、空口和停机审计继续执行。新增的 `wifi/roam.csv` 记录两端传播功率、车端关联和 G26–45 内含 TCP 负载的成功无线接收。`comm-audit/<ID>.json` 的 `evidence.roam.robots` 逐车给出遮挡参照时刻、掉关联和再关联回调。上下行的 `before`、`after`、`fresh` 分别为遮挡前最后收件、重新关联后首次收件、重新关联后新发的首条已收消息。对照组以同一遮挡参照时刻分界。各条消息按 TCP 末字节序号对应空口实收，再按 MR3 ID 对应网关放行记录。新关联成功和业务恢复分开计时。

## 固定输入台架

台架仅重放已闭合工单，不启动 Gazebo。以下命令需为 `NAME` 选取未使用的目录名。

```bash
/usr/bin/python3 -B -m tools.tb_roam.bench tbwf23x3 --name "${NAME:?}"
/usr/bin/python3 -B -m tools.tb_roam.audit local-runs/tbroam25dev/v2/bench/"$NAME"/{dual,roam}
```

沿用 [历史重放输入](../tb_wifi/threshold.py) 的入网时刻、原帧头、长度及车辆轨迹至 G45。G24.95–26.1 的 2,210 条无线业务保留实际载荷，其余按原长度填零。两档均核对全部重放字节。台架结果只说明通信机制。

| 车 | AP0 遮挡 | 失去 AP0 关联 | 关联 AP4 | 上行首次收齐 | 下行首次收齐 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | G27 | G28.005 | G28.126 | G29.400 | G30.021 |
| 2 | G32 | G32.715 | G33.336 | G34.401 | G35.023 |
| 3 | G37 | G37.938 | G38.060 | G39.402 | G40.020 |

[v2 对照](../../local-runs/tbroam25dev/v2/bench/tbwf23x3/dual/roam-audit.json)三车均保持 AP0 关联。[v2 切换](../../local-runs/tbroam25dev/v2/bench/tbwf23x3/roam/roam-audit.json)如表。两档各收齐 59,516 条无线业务，首个导航目标 #22640 的 155 字节通过原 PCAP 核验。

[v1 切换失败](../../local-runs/tbroam25dev/v1/bench/tbwf23x3/roam/worker.log)发生在 G32.715。错过信标的车端恰好正在发射，ns-3 的 `SwitchToOff` 回调补记实际发射时长，旧计数器将其误判为新的发射时间戳异常。v2 对同一发射只计一次并扣除未用时长。聚合帧的核验也改用接收开始时刻和 TCP 序号，因为单个 MPDU 可先交付 TCP，整帧成功接收回调随后才到。
