# EXP-07 配置冻结与重放

从工作区执行 `cd -P MARL_NS3`。命令使用项目既有 [ROS Python 环境](../../net01/ros-python.sh) 和 [本机运行依赖](../../docs/LOCAL_ENVIRONMENT.md)。[冻结清单](../../results/exploration-exp07/freeze.json)中的路径均相对于项目根目录。[结果和适用范围](../../results/exploration-exp07/README.md)

## 选择配置

| 用途 | 配置与固定参数 | 实跑依据 |
| --- | --- | --- |
| 默认与回退 | **F0 + A0 + C0**。枚举合法联合动作，参考速度 0.26 m/s，分配周期 5 仿真秒，前沿重叠折减半径 2 m。 | [原选择器](../../net01/room_coordination/plain_selector.py) · [折线挡墙工单](../../local-runs/e05maps/workorders/z0.json) |
| 跨图探索候选 | **F0 + A2 + C0**。按贪心效用选择，代价系数 0.2/m，可见性折减半径 10 m。保持原任务承诺和顺序准入。 | [实跑选择器](../../local-runs/e06maps/r2-src/tools/exp05/assignment.py) · [环廊工单](../../local-runs/e06maps/workorders/r2.json) |

[共同入口](../exp05/maps_hq.py)使用 ROS 直连传输 A0。分配器编号独立选择。[路线准入](../../net01/room_coordination/route_admission.py#L76-L84)只在候选模式为 `rl04_approach_v2` 且已设置初始路线冲突检查时安装，日志标记为 `room_counterflow_applied`，前缀 1.5 m、分离距离 0.55 m。保留原 SLAM、Nav2、[条件掩码](../../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py)、任务生命周期与保护。未启用 H1.1 或 F2，无运行时自动切换。

若需回退，先按原停止流程结束当前工单并保留失败证据。下一轮另建任务、另用会话号，保持原地图、起点和种子。开发图使用 [EXP-05 入口](../exp05/README.md#三图闭环扩展)指定同一 `--reference` 和 `--variant A0`，其余五图按 [EXP-06 规则](../exp06/README.md)使用原地图字母加数字 0，如环廊 `r0`。回退后的新一轮单列记录。

## 只读核验八图

```bash
bash net01/ros-python.sh -m tools.exp07.verify
```

[核验程序](verify.py)读取原任务的消费记录、工单绑定、实收候选及实际动作。对 [EXP-05 三图](../../local-runs/e05maps/audit/)及 [EXP-06 五图](../../local-runs/e06maps/audit/)的 A0/A2 共 16 个完整窗，每窗 G20–140，共 23 拍。预期输出为 `8 pairs, 368 decisions verified`。

- 对照 READY 中的预封存来源与当前文件，核对场景、起点、种子、覆盖分母、窗口和安装标记。[逐拍复算](../exp05/audit.py)从实际收到的 F0 候选开始，核对 701 维编码、A0 的选择与效用、A2 的意向与求解、三车条件掩码、请求 UUID 和动作终态。此步骤不重新生成 F0，不启动仿真或 SLAM。
- 从 [三视图](../analyze_t95_views.py)已有 CSV 重算质量合格样本的 T90、T95、末覆盖和 AUC，按[原口径](../exp03/rooms_compare.py#L27-L45)保留缺值。接触监测资格独立核对，不能从覆盖达标推断无接触。
- `freeze.json` 的 `pairs` 索引原始启动配置、逐窗指标和实跑源码快照，`sources_sha256` 只收录原工单已绑定的公共代码和分配程序。完整绑定在各轮 READY 的 `exp02.source_bindings`。启动失败 w0、h0 单列，宽门和开放厅使用原已登记补跑 w0r、h0r。接触证据缺口见 w0r、o2、h0r 各自的 `contact`。EXP-05 其他臂的未达和缺口保留在[历史结果](../../results/exploration-exp05/maps.md)中。

## 代表工单闭环重放

两批重放均采用原种子和参数，另用任务目录和会话号。两批分别报告，均不计入八图原始配对。核验检查输入一致和新窗自身的决策审计，仿真轨迹与 T95 可以变化。

下列命令用于在获准的新批次复现。设置全新短任务名 `task` 以及两个未使用的整数会话号 `z_session`、`r_session`。串行执行，日志写入新目录。任一运行异常退出时，先保留证据并检查宿主状态，禁止直接进入该轮后处理。

```bash
set -e
batch="local-runs/${task:?}"
mkdir "$batch"
mkdir "$batch/observe"
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output "/mnt/$batch/observe/build-placeholder.jsonl" --build-only > "$batch/build.log" 2>&1
python3 -B - "$batch" <<'PY'
import sys
from tools.exp06 import fixtures
fixtures.FIXTURES = fixtures.ROOT / sys.argv[1] / 'fixtures'
fixtures.qualify('r')
PY
python3 -B tools/exp05/maps_prepare.py z0 --task "$task" --reference h01 --variant A0 \
  --session "${z_session:?}" > "$batch/z0.prepare.log" 2>&1
mkdir "$batch/z0-src"
cp --parents tools/exp05/maps_prepare.py tools/exp05/maps_hq.py "$batch/z0-src/"
python3 -B tools/exp06/prepare.py r2 --task "$task" --session "${r_session:?}" > "$batch/r2.prepare.log" 2>&1
```

[原运行器](../exp02/run.py)负责工单放行与设备退出。每轮审计要求 `post-exit/<id>/proof.json` 已确认写入进程退出并完成证据复制。使用新批次的空输出目录，避免覆盖既有审计。

```bash
set -e
for id in z0 r2; do
  python3 -B tools/exp02/run.py --task "$task" run "$id" > "$batch/$id.run.log" 2>&1
  if [ "$id" = z0 ]; then
    audit=tools/exp05/maps_audit.py
  else
    audit=tools/exp06/audit.py
  fi
  python3 -B "$audit" "$batch/$id" > "$batch/$id.audit.log" 2>&1
  bash net01/ros-python.sh -m tools.exp07.verify --reproduction "$batch/$id"
done
```

### 首批 e07rep 通过 0/2

[首批输入对照](../../local-runs/e07rep/replay-inputs.json)使用会话号 2026124201 和 2026124202。[z0](../../local-runs/e07rep/z0/result.json) 在 G27.88 中断，缺退出与复制证明。[r2](../../local-runs/e07rep/r2/result.json) 仿真运行 120 秒，退出后工程资格检查失败，[执行记录](../../local-runs/e07rep/execution.jsonl)标记为 `UNQUALIFIED_PRESERVED`。[r2 的 CLI 零匹配辅助复核](../../local-runs/e07rep/r2.optional-cli-audit.json)只替换守护进程退出判据，不改变原资格。两轮均保留原始记录，不分析 bag，不报告 T95。

### 独立工程诊断 e07iso 通过 2/2

诊断前按[会话和进程身份](../../local-runs/e07iso/previous-z0-cli/before.json)确认一个属于首批 z0 的残留 ROS CLI 守护进程。经 pidfd 发送 SIGINT 后[确认该进程退出](../../local-runs/e07iso/previous-z0-cli/result.json)。这项清理不能补齐 z0 的退出证明，也无法据此判定首批失败原因。

按[诊断输入对照](../../local-runs/e07iso/replay-inputs.json)逐轮独立启动，运行期间不并发 ROS 检查或离线回放。保持原验证器不变。[两轮执行记录](../../local-runs/e07iso/execution.jsonl)均为 `QUALIFIED_WINDOW`。已有审计可直接只读核验，不会启动仿真。

```bash
bash net01/ros-python.sh -m tools.exp07.verify --reproduction local-runs/e07iso/z0
bash net01/ros-python.sh -m tools.exp07.verify --reproduction local-runs/e07iso/r2
```

| 工单与会话 | 退出证明 | 逐拍核验 | 中央 T95（仿真秒） | 末次有效覆盖 |
| --- | --- | --- | ---: | ---: |
| [z0 · 2026124211](../../local-runs/e07iso/workorders/z0.json) | [完整](../../local-runs/e07iso/post-exit/z0/proof.json) | [23 拍](../../local-runs/e07iso/audit/z0.json) · [核验输出](../../local-runs/e07iso/z0.verify.log) | 39.22 | 99.90% |
| [r2 · 2026124212](../../local-runs/e07iso/workorders/r2.json) | [完整](../../local-runs/e07iso/post-exit/r2/proof.json) | [23 拍](../../local-runs/e07iso/audit/r2.json) · [核验输出](../../local-runs/e07iso/r2.verify.log) | 94.06 | 95.87% |

[单轮核验](verify.py#L160-L181)先查执行末状态和退出复制证明，再核对本轮实际收到的候选、动作与审计。程序将原工单和重放工单的算法源码绑定分别与冻结清单对应子集逐项比对，要求工单内容、场景、世界、起点、种子、分母及参数一致，同时要求会话号已更换。通过表示本批两个代表条件可按工单复现，不消除首批的工程失败。
