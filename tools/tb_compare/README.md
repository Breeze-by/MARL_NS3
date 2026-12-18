# Waffle 四图三种子对照的运行与复核

> 本页用于四图筛选批的历史复核和原条件复现。新 Waffle 常规探索请使用[中央 T98 运行入口](../tb_t98/README.md)。T95 仅记时，T98 触发停机，正常自主预算上限为 120 仿真秒。

[预登记协议](../../results/tb-compare/protocol.md) · [实际计划](../../local-runs/tbcmp15/plan.json) · [EXP-07 冻结与回退](../exp07/README.md) · [本机依赖](../../docs/LOCAL_ENVIRONMENT.md)

固定 TurtleBot3 Waffle、Gazebo Classic、ROS 2 直连及 C0，比较两种前沿生成器和四种分配器。主比较为 F0A2 对默认 F0A0。工单 `z1f1a2` 表示折线挡墙第一个种子、F1 波前、A2 效用衰减。身份末尾的 `r` 表示自主前启动失败后的独立补跑。

从工作区执行 `cd -P MARL_NS3`。以下命令在项目物理根目录运行。先查看 96 个计划位置，预览不会启动仿真或写入目录。

```bash
task=tbcmp15
python3 -B -m tools.tb_compare.batch --task "$task" preview
```

## 只读复核与图表

所有计划位置处理结束后，使用 [report.py](report.py) 从工单、退出证明和已审核记录生成新表。不需要重启 ROS、重读 bag 或执行策略。使用新输出目录，保留原始统计。

```bash
out=$(mktemp -d local-runs/tb-report-XXXXXXXX)
OPENBLAS_NUM_THREADS=1 python3 -B -m tools.tb_compare.report --task "$task" --output "$out"
printf '%s\n' "$out"
```

| 输出 | 如何阅读 |
| --- | --- |
| `attempts.csv` | 每次尝试一行。原启动失败保留，`replaced` 表示已有后继工单。列出中央和两种诊断视图的 T95、AUC、监测资格、每车选点与行驶距离。 |
| `pairs.csv` | 每个地图种子逐项比较。七个组合对默认，再列 A1、A2、A3 各自的 F1 对 F0。A0 的 F1 对 F0 已在前七项中。 |
| `effects.csv` | 按图及全体汇总。差值为候选减参照。时间差为负表示更快。`paired` 取双方均可评价的区组，`strict` 另要求双方双源监测合格，`common8` 取八组合均可评价的区组。AUC、全窗与达标前距离各列有效配对数。 |
| `t95.png`、`differences.png` | 前者逐种子标出各组合的实际达标时间及监测缺口，后者展示对默认的限制时间差。 |

团队与每车里程复用[原阶段 v2 轨迹算法](../stage-v2-communication/stage-v2-transport-ppo/compare_policies.py#L68-L150)。按 `trajectories.csv` 的实测 XY 点累计，截取 G20 至中央达标时刻及 G20–140 两段。边界线段按重叠时长折算。缺测或采样断档时保留缺值。未达时只比较全窗里程。进展取消只统计保护器确认且对应同一 UUID 真实取消终态的目标。

## 获准的新批次与续跑

`tbcmp15` 已有登记，接手该批次直接核对计划和进度。以下准备命令仅用于新授权、空白的任务目录。批次名使用 `tb` 开头的短小写字母数字串。更换名称不会改变这份预登记设计中的种子与会话号。

```bash
python3 -B -m tools.tb_compare.batch --task "$task" plan
python3 -B -m tools.tb_compare.batch --task "$task" seal
```

[批处理](batch.py)创建四图静态资格、计划和独立接触观察器。[准备器](prepare.py)按计划绑定实际地图、起点、种子、算法和源码快照。[中央入口](hq.py)选择 F0 或 F1，后续使用原分配与路线准入。运行期间不编辑绑定源码，不并发启动其他 ROS、Gazebo 或离线重放。

以下命令按计划串行执行下一份工单。`--limit` 控制本次最多处理多少份。收到中断请求时，先让当前工单走完停止、退出与审计流程。

```bash
python3 -B -m tools.tb_compare.batch --task "$task" run --limit 1
```

### 判断进度和异常

- `execution.jsonl` 记录实际启动与退出，`progress.jsonl` 记录已处理的计划位置。[审计](audit.py)要求原运行器给出 `QUALIFIED_WINDOW`，确认目标归属闭合、安全停止、进程退出和证据复制后才读包。随后检查生效车型、种子与配置、23 拍分配、合法掩码、实际请求和终态。完整审计写入 `audit/<身份>.json`。
- `AUDITED` 表示该窗已审核。完整合格且有有效覆盖的未达窗保留 T95 缺值，限制时间取 120 秒。两路接触记录分别核查，监测缺口保留未知。发现实际非地面接触或车辆未移动时暂停复核。核查 `observe/`、`analysis-<身份>/summary.json`、`<身份>/launch.log` 与 `post-exit/<身份>/proof.json`，保留失败和原始记录。
- 若已有释放记录而退出或审核不完整，先查明所处阶段。不要删除记录或重新启动同一身份。保留 `UNQUALIFIED_PRESERVED`、`STOPPED_WITH_CLOSURE` 原结局。只有批处理确认宿主和观察器退出、无所属进程残留后，才可对当前失败项选择下表中的一项。

| 情况 | 批处理命令 |
| --- | --- |
| 自主前启动失败，核准同条件另跑一次 | `python3 -B -m tools.tb_compare.batch --task "$task" retry "$id" --reason "$reason"` |
| 原失败经核查后保留，不另跑 | `python3 -B -m tools.tb_compare.batch --task "$task" review-skip "$id" --reason "$reason"` |

`id` 是失败工单的实际身份，`reason` 填写已核实的原因与证据位置。`retry` 登记 `reviews.jsonl`，创建末尾追加 `r` 的新工单，会话号加 100。再次使用 `run` 执行。自主后的失败、未达和证据缺口均不补跑。按 [EXP-07 原流程](../exp07/README.md)可另行选择冻结默认配置。
