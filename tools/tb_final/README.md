# TurtleBot3 Waffle 十图对照的运行与复核

> 本页用于十图确认批的历史复核和原条件复现。新 Waffle 常规探索请使用[中央 T98 运行入口](../tb_t98/README.md)。T95 仅记时，T98 触发停机，正常自主预算上限为 120 仿真秒。

[试验协议与选择顺序](../../results/tb-final/protocol.md) · [实跑计划](../../local-runs/tbfinal16/plan.json) · [执行记录](../../local-runs/tbfinal16/execution.jsonl) · [EXP-07 原版与回退](../exp07/README.md)

从工作区执行 `cd -P MARL_NS3`，进入项目物理路径。沿用[本机依赖](../../docs/LOCAL_ENVIRONMENT.md)和[上一批 Waffle 运行器](../tb_compare/README.md)。[本批入口](batch.py)指定十张图、三种组合和新工单身份。[原中央入口](../tb_compare/hq.py)与 [C0 路线准入](../../net01/room_coordination/route_admission.py)保持不变。所有工单均为三车 ROS 直连，无线链路和固定通行任务单列。

## 读取结果

`tbfinal16` 为本批目录。查看顺序不启动仿真。工单 `o1f0a0` 表示错位房间第一组种子的 F0 + A0 + C0。另两臂为 `f1a1` 和 `f1a2`。字母 `r` 出现在首位表示环廊房间，在末位表示同条件的独立补跑。

```bash
task=tbfinal16
python3 -B -m tools.tb_final.batch --task "$task" preview
tail -n 3 "local-runs/$task/progress.jsonl"
```

计划位置全部处理后，在新目录生成汇总、静态布局图和瓶颈通行核查。每次输出使用新文件名，保留旧表和原始证据。

```bash
out=$(mktemp -d local-runs/tb-final-report-XXXXXXXX)
OPENBLAS_NUM_THREADS=1 python3 -B -m tools.tb_final.report --task "$task" --output "$out"
OPENBLAS_NUM_THREADS=1 python3 -B -m tools.tb_final.layouts --task "$task" --output "$out/layouts.png"
OPENBLAS_NUM_THREADS=1 python3 -B -m tools.tb_final.bottleneck --task "$task" --output "$out/bottleneck.csv"
```

- `attempts.csv` 保留首次失败及其后继工单。无自主、提前退出、有效覆盖缺测和完整未达分开记录。
- `summary.csv` 区分各臂可评价窗口 `eligible`、双源合格窗口 `strict`、三臂均可评价的共同区组 `common3` 和三臂均双源合格的区组 `strict3`。
- `pairs.csv`、`effects.csv` 给出逐种子和汇总差异。两臂对照的 `paired`、`strict` 仅要求这两套配置具备相应资格。各 `omit_*` 项逐一排除一张图，以检查结论是否依赖某种布局。
- `t95.png`、`completion.png` 展示实测用时和达标情况。`layouts.png` 展示地图、起点和静态几何可见范围。单车瓶颈的 T95 与车辆实际贯通分开核对。
- [瓶颈审计](bottleneck.py)读取 b 图已闭合的独立车体观测，生成 [`bottleneck.csv`](../../results/tb-final/bottleneck.csv)。先看 `pose_qualified`，再对照 `through_by_T95` 与 `through_full`，分别判断达标前和全窗是否已有车从一端驶至另一端并清空。位姿证据不足时保持未知。

## 准备与串行运行

本批已封存。接续已有任务只需查看日志并从下一项继续。以下准备命令供获准的新批次使用，传入未占用的短任务名。原始种子、执行顺序与会话号段由 `schedule` 固定，改任务名不会改变这些条件。

```bash
task=tbnewtest
python3 -B -m tools.tb_final.batch --task "$task" plan
python3 -B -m tools.tb_final.batch --task "$task" seal
```

`plan` 在新目录写入计划、[地图与几何资格](maps.py)，独立构建 Gazebo 原生接触观察器。`seal` 向[原工单准备器](../tb_compare/prepare.py)传入每组共享的物理和原生种子，绑定场景、配置、代码和实际入口。只有 `run` 启动仿真。运行期间不修改绑定源文件，不并发其他 ROS、Gazebo 或离线重放。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B -m tools.tb_final.batch --task "$task" run --limit 1
```

每次从已处理的计划位置之后开始，`--limit` 指定这次最多执行几项。原宿主退出后，[审计入口](audit.py)先核对停稳、写入进程退出和复制证明，再按[原审计](../tb_compare/audit.py)检查实际车型、种子、23 拍候选与动作、条件掩码、派发及 Nav2 UUID。结果在 `audit/<工单>.json`。接触监测不完整时保留未知状态，另查 `analysis-<工单>/summary.json` 和 `observe/`。

## 异常与恢复

先核对 `execution.jsonl`、`progress.jsonl`、`<工单>.host-exit.json`、原始启动和保护日志。发现接触、三车实动不足、未闭合或审计错误时先停查。已进入自主窗口的工单、监测缺口和未达均不得补跑替换。原始资格和文件始终保留。

| 查明的情况 | 操作 |
| --- | --- |
| 自主前启动失败，且所有进程均已退出 | `python3 -B -m tools.tb_final.batch --task "$task" retry "$id" --reason "$reason"` |
| 失败已查明、现场无主且该次不再运行 | `python3 -B -m tools.tb_final.batch --task "$task" review-skip "$id" --reason "$reason"` |

`id` 为实际失败身份，`reason` 记录原因和依据。仅允许一次自主前补跑。后继工单保留原地图、起点、种子和算法，身份末尾追加 `r`，会话号加 100。两种操作完成后再用 `run` 串行继续。无闭合证明的记录不读包。
