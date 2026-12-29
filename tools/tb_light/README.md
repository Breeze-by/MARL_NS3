# 保留本地导航，减少车端发往中央的消息

**[项目 v3.2.0](../../docs/releases/project-v3.2.0.md) 通过 `tools.tb_light` 新建单 AP 工单时，固定每 1 仿真秒进行一次全队决策。** 默认使用 `light`，显式指定 `--profile compact` 可保留完整上行对照。两组都使用[逐帧无损压缩](../tb_compact/README.md)、[最后实收观测](../tb_hold/README.md)和同一套计时探针。保留三台 Waffle、F1 + A2 + C0、车端 SLAM 和 Nav2、独立监督、控制和停机流程。

## 三个时间参数

| 参数 | 新单 AP 工单的含义 |
| --- | --- |
| `decision_period_s = 1.0`，`tb_rate.period_ns = 1000000000` | 从 G20 开始自主探索，G21 首拍，G139 末拍，最多 119 拍。每拍为全队决策，忙车可以继续已有任务。 |
| `tb_rate.goal_ttl_ns = 1000000000` | 从新目标时间戳起算。到达车端时已满 1 仿真秒，端口拒收。若在 Nav2 接纳时才满 1 秒，车端不授予运动许可并触发保护。已获许可的目标可跨拍执行。 |
| `tb_light.period_ns = 100000000` | `light` 仅用这个 0.10 仿真秒间隔限制常规导航反馈上行。`compact` 记录分类但转发完整反馈。 |

以上决策周期和目标时限同时适用于 `good` 与 `load:240`，建单时无需传入周期参数。[40 轮周期实验](../../results/tb-rate/README.md)只覆盖 `good` 与 `light`，仿真速度为 0.25 倍。1 秒组 5/9 轮合格且守时。

## 两组有什么区别

| 工单参数 | `compact` | `light` |
| --- | --- | --- |
| 本地地图、局部代价图、禁行掩码、共享导航图 | 四类消息均用 zlib level 1 逐帧无损压缩 | 相同 |
| 上行动态 TF，流 23、43、63 | 转发原有上行候选 | 仅省去全部变换都属于车体到左右轮的消息 |
| Nav2 动作反馈，流 226、246、266 | 完整转发，记录按同一规则会如何分类 | 按每车仿真钟限频，换目标和恢复次数变化可立即发送 |
| 目标请求与应答、状态、结果、取消、就绪、定位和运动保护 | 保留原流程 | 相同 |

[筛选](uplink.py)在每辆车的本地端口、原方向筛选之后、发布到 R92 之前进行。车内订阅不变。`map → odom` 和混合 TF 消息保留，静态 TF 不经过新筛选。每辆车独立跟踪当前目标 UUID。与当前目标所有者不符的反馈记为 `not_owner`，不改写本车计时状态。当前目标第一条反馈立即发送，恢复次数变化也立即发送。其余反馈距上次选中至少 0.10 仿真秒才发，超过 10 Hz 的事件更新因而可能出现。R92 不保留被省去的旧反馈等待补发。

## 运行与封存

从项目物理根目录执行。检查共享主机资源，每个工单使用独立任务名、会话号和输出目录。必须指定 `--arm good` 或 `--arm load:240`，后者另设提供负载为 240 Mbit/s 的同频竞争站。可参考[历史排程](../../local-runs/tblt25/schedule.csv)固定每对的地图、起点、物理和无线种子、网络工况与派单节拍。没有额外的定时延迟或概率丢帧。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -B -m tools.tb_light --task "${TASK:?}" --arm "${ARM:?}" \
  plan --case "${CASE:?}" "${SEED:?}" "${SESSION:?}" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_light --task "$TASK" --arm "$ARM" run
```

需要完整上行对照时，在另一张新工单的 `plan` 前加 `--profile compact`。`run`、`archive` 和内部 `--evaluate` 省略配置时读取该工单 `plan.json` 中的 `tb_light.profile`。显式指定的配置必须与计划一致。上行筛选标识沿用 `waffle-timed-uplink-v1`。

复现[原 5 秒 Light 工单](../../docs/releases/stage-v3-light-v1.0.0.md)时参考[项目 v3.1.0](../../docs/releases/project-v3.1.0.md)，使用工单绑定的源版本和原机环境。旧工单保持封存周期和源码校验，不要改写计划或绑定。双 AP、D0 和实车配置不受影响。

[入口](__main__.py)在工单自己的 `comm/ports.py` 和运行器中安装观测及筛选，独立[网关](gateway.py)加载相同的编解码器与计时器。`plan.json` 与 `prepared/<ID>.json` 的 `ready` 中均有 `tb_light` 配置，记录版本、模式、时钟、周期和轮轴边。运行时核对 `ready/<ID>.json` 与已绑定源码。`tbli26cp0` 和 `tbli26li0` 仅用于建单验证。

## 从端口到无线收件

| 记录 | 如何核对 |
| --- | --- |
| `<ID>/light-uplink.json` | 每车上行候选逐条记录。TF 保存边数、轮轴边数，反馈保存 UUID、当时的目标所有者、恢复次数和分类。`published` 只在端口的真实发布调用返回后置为真，主动过滤为假 |
| `<ID>/robot-ports.json` | 实际发布数与 `to_sim` 对照，反馈另核对 `feedback_publications` 记录。运动任务的接纳与撤销以车端 UUID 证据为准 |
| `audit/<ID>.json` | 原有网关、独立观察者、动作、通信连续性、双源接触与退出验收保持原判。未被主动筛掉的消息仍须通过原审计 |
| `comm-audit/<ID>.json` | `evidence.light.robots` 按车端仿真钟统计自主期的 `arrived`、`filtered`、`published` 和各分类，`all_phases` 覆盖预热与收尾。对照组的分类仅供观察，主动过滤数为零 |
| `wifi/txrx.csv` | 按原生入网时刻统计实际帧数和带 58 字节报头的 MR3 字节。只取业务通道 1–3，跨结束边界才收齐的入网帧另列。车端发布与原生入网采用不同的时刻，不能直接把两者的窗口差记为丢包 |

## 怎样理解耗时

- **仿真钟。** 自主窗口为 G20 至该轮结束，左闭右开。T95 是进度记录，首次质量合格的中央 T98 触发停机。完整运行至 G140 仍未达才在限制用时中计 120 秒，T98 仍留空。按共同窗口比较运动时，以双方较早结束为界。失败与补测分别保留。
- **主机钟。** [计时器](timing.py)对四类栅格分别记录提交、整帧收齐处理及内部编解码的单调时钟耗时与线程 CPU 时间。外层已包含内层，不重复求和。按实际处理回调所在的 R92 步聚合；与 10 毫秒比较仅衡量实时倍率为 1 时的工作量，不能据此断言错过真实设备的截止时间。
- **业务交付。** `evidence.compact` 的 `checked_frames` 与 `evidence.timing.timed_grid_admissions` 均按入网时刻统计候选栅格。原始与实际入网字节遵循[压缩实验口径](../tb_compact/README.md#审计和统计口径)。端口筛掉的消息尚未进入压缩器，不能把它们计入编解码节省的字节。
- **使用时效。** 禁行掩码从源生成至端口发布、车域实际接收和车端许可检查的年龄分别记录。旧时限越过次数与实际保护事件分开。本地网关状态心跳用主机单调时钟，独立于无线传输和掩码的仿真年龄。

## 离线核对

下列命令不启动仿真。测试包含普通反馈周期、同刻切换 UUID、迟到旧反馈、恢复次数变化、纯轮轴与混合 TF、端口实际发布计数及核验失败。最后一条命令只复核原 5 秒 `tblt25` 批次，输出到 `results/tb-light/`。多档周期实测另见[逐单表](../../results/tb-rate/summary.csv)。

```bash
/usr/bin/python3 -B -m unittest tools.tb_light.test_entry tools.tb_light.test_uplink
/usr/bin/python3 -B -m tools.tb_light.report
```
