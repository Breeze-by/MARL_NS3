# EXP-02 碰撞与死锁专项入口

本工具使用工作站留存的 ROS 2 Humble、Gazebo Classic、冻结的导航 v2 模型和 ROS-A0 运行环境。执行前先查 [阶段计划](../../NEXT_STAGE_EXPLORATION_PLAN.md) 和 [专项定义](../../docs/EXP01_EXPERIMENT_PROTOCOL.md)。工单、原始 ROS/Gazebo 记录、进程与安全闭合证据留在各自的本机任务目录。

## 固定目标和探索复现

- 固定目标工单在原 G25–135 的 5 仿真秒决策网格上进入。目标使用公共坐标并经原任务分配器预留、本机地图检查、Nav2 动作和独立急停链。它使用预置目标代替 F0、L6 和 C0 的候选路线筛选，因此结果说明执行层对已给定任务的响应。
- 工单使用 `mode: exploration` 且目标表为空时，保留 F0、A0 策略和 C0 原逻辑。使用固定任务观察的行为和完整探索行为分别报告。
- `scenarios.py` 为直接实跑和待实现的诊断干预生成静态工单。带 `injections` 的故障注入或静态不可行工单先做模型诊断，只有独立接线和安全验证后才有实跑资格。

## 在绑定工作站重放

以下示例使用新任务目录和未用过的会话号。每个 `prepare` 保存选择的世界、位姿、种子、工单和源码绑定。每个 `run` 消耗一个物理尝试。若发生工程失败，保留整套目录，使用新的物理 ID 做有记录的后继工单。

```bash
python3 -B tools/exp02/scenarios.py --scenario S01-v2-simultaneous --out-dir local-runs/e02r/fixtures
mkdir -p local-runs/e02r/observe
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output /mnt/local-runs/e02r/observe/build-placeholder.jsonl --build-only

python3 -B tools/exp02/run.py --task e02r prepare s01a \
  --scene local-runs/e02r/fixtures/S01-v2-simultaneous/scene.json \
  --workorder local-runs/e02r/fixtures/S01-v2-simultaneous/fixed-goals.json \
  --session 2026122501 --native-seed 818420037 --native-contacts

python3 -B tools/exp02/run.py --task e02r run s01a

python3 -B tools/exp02/analyze.py --run local-runs/e02r/s01a \
  --calibration local-runs/e02cal/run-20261210-140904/summary.json \
  --output local-runs/e02r/analysis-s01a
```

独立 ROS 记录器写入 `observe/<id>.jsonl`。启用全碰撞体接触流时另写 `observe/<id>.native.jsonl` 和覆盖时间。目标、反馈和进展事件在 `<id>/controller/`，仿真轨迹位于 `<id>/trajectories.csv`。进程、动作请求、安全停机和临时证据复制证明位于 `post-exit/<id>/proof.json`，工程未闭合时查 `execution.jsonl` 及 `driver-logs/`。

## 重建已登记的交叉口、窄道和门洞工单

[重放输入](../../results/exploration-exp02/replay-inputs.json) 保存 v4/v5 实际使用和预先封存的完整目标工单、起点、世界来源与种子。是否实跑见 [执行日志](../../local-runs/e02v4/execution.jsonl)。以窄道同发为例，先按 `generator_scenario` 和 `scene_generation_seed` 生成世界与场景，再单独导出实际目标工单。

```bash
python3 -B tools/exp02/scenarios.py --scenario S02-v3-simultaneous \
  --out-dir local-runs/e02-replay/fixtures --physics-seed 1430640880

python3 -B - <<'PY'
import json
from pathlib import Path

manifest = json.loads(Path("results/exploration-exp02/replay-inputs.json").read_text())
workorder = manifest["cases"]["s02sv4"]["workorder"]
with Path("local-runs/e02-replay/s02-input.json").open("x") as stream:
    json.dump(workorder, stream, indent=2)
    stream.write("\n")
PY
```

重建世界的种子保留在世界名中。实际物理种子和原生种子应另外按 `recorded_seeds.physics_seed` 和 `recorded_seeds.network_seed` 传给上面的 `prepare --physics-seed` 与 `--native-seed`，本例分别为 `1008832944` 和 `1858874336`。使用导出的 `s02-input.json` 和生成的 `scene.json`，另换未使用的物理 ID、会话号和记录目录。六组重建 SDF 已与实际封存输入逐一比对。其余运行依赖见当前工作站的 [归档索引](../../archive/README.md)。

接触标定使用 `calibrate.py` 在隔离域运行。当前标定独立区分了无接触、车身碰墙和车轮单独触碰的物理记录。分开保存 Gazebo 碰撞体源流和 ROS 车身探头，并记录两者的仿真源时间。常规 Gazebo 真值采集只读，不是探索或协调的业务输入。

## 收尾配对与受控干预

[新增配对工单](../../results/exploration-exp02/closeout-paired-plan.json)给出两个新增种子的运行次序。根据原始 `execution.jsonl` 与每次独立 `summary.json` 生成配对报告。

```bash
python3 -B tools/exp02/closeout_summary.py \
  --plan local-runs/e02close/paired-plan.json --prior-dir local-runs/e02v4 \
  --evidence-map local-runs/e02close/evidence-selection.json \
  --out-dir local-runs/e02close/pair-report
```

主动运动干预使用另立的 S06/S07 工单。`motion_hold_prepare.py` 的参数与 `run.py prepare` 相同，省去 `prepare` 子命令。它在标准封存前绑定仅供试验的启动中继，执行时仍用标准 `run.py --task <task> run <case>`。S07 对照与延迟臂使用相同的中继及话题接线。中继按 Gazebo 时钟和已接受的原生 Nav2 UUID 操作，Gazebo 位姿真值由独立记录器采集。 [S06 工单与验收](S06.md) · [阶段专项报告](../../results/exploration-exp02/README.md)

原闭合计算要求 CLI 守护进程有明确退出记录。若原记录显示同一次归档扫描零匹配、零信号、目标退出字段为空且清理成功，可用 `optional_cli_audit.py <run-dir> ...` 辅助复核其余原工程检查。原验证器先按原条件重放，再只针对一致的零匹配记录采用互补的判据。报告原拒绝和辅助结论，原资格、原始文件、接触流资格和临时 RAM 保留状态均沿用原账。 [复核输出](../../results/exploration-exp02/closeout-optional-cli-audit.json)
