# 复核 ns-3 同步精度实验

[研究结果](../../results/tb-sync/README.md) · [逐项记录](../../results/tb-sync/attempts.csv) · [分组均值](../../results/tb-sync/summary.csv) · [同轮配对差](../../results/tb-sync/pairs.csv) · [本机重放计划](../../local-runs/tbsync22/plan.json)

**入网时刻决定帧何时交给模拟 TCP，推进步长决定 ns-3 何时向外返回结果。** 用同一输入分别改变两者，可以分清无线收件是否变化，以及收件后等到步末花了多久。

## 输入与窗口

[原 Wi-Fi 研究](../tb_wifi/README.md)提供 56 个合格来源，含补测。常规无线、同频竞争和额外衰减各 19、19、18 轮。每轮沿用原种子、无线参数、位置轨迹、业务方向和顺序。只重放网络，车辆不受重放结果驱动。

| 范围 | 每档业务输入 | 起止与排空 |
| --- | --- | --- |
| A · `clip` | 从原始 `replay.bin` 按原入网时刻取 91,621 帧，逐字节重放 | 从 G0 恢复位置和背景流，只有 `[G24.95, G26.10)` 的业务进入网络。继续推进至 G26.50，保留 400 ms 尾段。片段前没有原业务的 TCP 与队列历史 |
| B · `full` | 原自主窗内 5,295,198 帧。其中 91,994 帧保留实际字节，其余恢复原 MR3 头并按原长度填零 | 从 G0 重建预热，按 `[G20, 原自主结束)` 计量。保留原始收尾和排空边界，必要时最多再推进 3 秒 |

G 表示 R92 仿真秒。上述计数排除 AP 本地监督流。原始文件按**批次末时刻**保存，包含片段边界外的帧，故 B 的原字节帧略多。全程 `q10` 逐行核对原 TCP 写入、收齐时刻及原生计数。填零可复核等长传输，无法复现消息内容引发的应用行为。

## 怎样改变时间

[输入重建](inputs.py)从网关单调时钟读取帧的进入时刻，按相邻两个 R92 时钟回调间的相对位置映射到原 10 ms 区间。缺少回调时由相邻已知回调插值，越界值限在区间内。所得纳秒值是步内时间估计。分步时沿用对应原批次的三车位置。

| 档位 | 入网时刻 | 推进步长 |
| --- | --- | --- |
| `q10` | 原时刻 | 原始 10 ms 批次，保留跳拍 |
| `fixed5`、`fixed1` | 原时刻 | 分别 5、1 ms |
| `q5`、`q1` | 将步内估计向下取整到 5、1 ms 网格 | 分别 5、1 ms |
| `fine10`、`fine` | 直接采用步内估计 | 分别 10、1 ms |

`fixed5` 和 `fine10` 仅在 A 使用。比较 `fixed1` 与 `q10` 可单看推进步长，比较 `fine` 与 `fixed1` 可在相同推进步长下看入网时刻。各档均保留原来的计量对象。

另做两种不按单步归一化的时差复核。

- [`gaps`](gaps.py) 将 A 的首帧对齐到其步内估计，其后用相对首帧的宿主单调时差乘 **0.25**，允许跨越原步或原窗末端。[时差对照表](../../results/tb-sync/gaps.csv)统一统计到 G26.50。
- [`intervals`](intervals.py) 在 B 的每个自主窗内单独计算统一倍率 `(fine末 − fine首) / (宿主末 − 宿主首)`，取首末帧时含监督流。每帧入网时刻为 `fine首 + 相对首帧的宿主时差 × 倍率`，取最近纳秒。这样保留相对间隔，首尾都与 `fine` 对齐。沿用原批次时刻和位置，窗外帧不变。[全程时差表](../../results/tb-sync/intervals.csv)中的配对差为 `intervals` 减参考档。

## 读表与重放

在项目根目录运行下列命令，需保留本机原始记录与缓存。第一条重新核验主实验并打印均值，第二条检查原始片段的时差输入，均不启动仿真。

```bash
/usr/bin/python3 -B -m tools.tb_sync.report
/usr/bin/python3 -B -m tools.tb_sync.gaps check
```

给 [`report`](report.py) 加 `--write --output 新目录` 可另存三表。主表按原始入网时刻选帧，`in_window_fraction` 只计窗内收齐，`delivery_fraction` 包括跨窗收齐。TCP P95 从本档入网算到对端收齐整帧，`step_wait` 单计收齐到步末的时间。

已有片段重放记录时，运行以下命令可直接复核公开的 [`gaps.csv`](../../results/tb-sync/gaps.csv)，不启动仿真。输出与原表逐字节一致时，`cmp` 不打印差异。

```bash
/usr/bin/python3 -B -m tools.tb_sync.gaps export | cmp - results/tb-sync/gaps.csv
```

`gaps export` 读取 `q10`、`q5`、`q1`、`fine` 和 `gaps` 的原生收件与无线计数，统一计算 G24.95 至 G26.50 的结果。全批包含 15 行分组统计和 280 行逐轮记录。组内帧数及字节数求和，重试率、每 MiB 重试次数、发送时长及 TCP 延迟分位数按来源轮次等权平均。用 `--output 新文件.csv` 可另存，已有文件不会覆盖。

重试率分母为 AP 与三车的数据 MPDU 发送尝试，含重试和纯 TCP ACK。每 MiB 按送入的无线 MR3 总字节归一化。空口时间为四台设备发射时长之和，重叠可重复计入，背景站单列。A 的 `through_tail_*` 包含尾段。各轮等权，配对差为本档减对照档。重放结果不用于重算 T95 或 T98。

**新重放需单独授权。** [主入口](runner.py)使用固定目录 `local-runs/tbsync22/`。下列顺序适用于保留原始工单和已绑定原生程序、尚未生成重放计划和结果的独立工作区。

```bash
/usr/bin/python3 -B -m tools.tb_sync.inputs --write
/usr/bin/python3 -B -m tools.tb_sync.runner plan
/usr/bin/python3 -B -m tools.tb_sync.runner pilot
/usr/bin/python3 -B -m tools.tb_sync.runner run
/usr/bin/python3 -B -m tools.tb_sync.report --write
/usr/bin/python3 -B -m tools.tb_sync.gaps run
/usr/bin/python3 -B -m tools.tb_sync.gaps summary
/usr/bin/python3 -B -m tools.tb_sync.gaps export --output results/tb-sync/gaps.csv
/usr/bin/python3 -B -m tools.tb_sync.intervals run --jobs 4
```

`gaps summary` 在本机重放目录保留 `q10`、`fine` 和 `gaps` 三档对照。公开的五档表用 `gaps export` 导出。全程 `intervals run` 完成后自动出表，只有记录齐备且表格尚不存在时才单独用 `intervals summary` 导出。
