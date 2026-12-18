# EXP-05 任务分配对照

本批只比较 L6。离线部分每拍由 [EXP-04 回放器](../exp04/replay.py) 重建历史 F0 观测和 C0 约束，在同一份候选、里程、活动目标和任务历史上计算 A0–A3。下一拍重新读取历史收件。反事实选择不会改变地图、路线或任务状态。闭环部分逐轮独立运行。实验范围见[预登记](../../NEXT_STAGE_EXPLORATION_PLAN.md)。

## 离线运行

从工作区执行 `cd -P MARL_NS3`。需要保留原始 PolicyTrace、控制器与同伴收件、共享图发布记录和活动路径 bag。以下命令只在 ROS Python 环境中离线读数据。

```bash
bash net01/ros-python.sh -m unittest tools.exp05.test_assignment
out=$(mktemp -d local-runs/e05-review.XXXXXX)
bash net01/ros-python.sh -m tools.exp05.compare --output "$out" --jobs 6 \
  local-runs/e03finish/r06 local-runs/e03fix/r0{7,8} local-runs/base26-v2/h0{1,2,3}
```

[首批结果](../../local-runs/e05/comparison/)覆盖紧凑 Rooms 三轮、折线挡墙、宽门和侧龛柱廊各一轮。每轮写入 `<id>.jsonl` 逐拍证据和 `<id>.json` 汇总。输出采用独占创建，复核时使用新目录。任一校验失败会中止对应轮，已写的部分行不能计作完整结果。

## 选择和准入

| 分配器 | 原始意向 |
| --- | --- |
| [A0](../../net01/room_coordination/plain_selector.py) | 原选择器枚举合法联合动作，按共享边界面积、重叠折扣和预计用时计算收益率。原生只有联合选择，表中 `raw_choices` 与 `choices` 共用该值。 |
| A1 | 各车独立选局部路径成本最低的可达目标，平手取较小索引。 |
| A2 | Burgard 贪心分配。初始效用为 1，评分扣除 0.2/m × 局部路径成本。已有承诺和新选目标在 10 m 内按距离衰减其余候选效用，重复目标格移除。沿格心连线检查所有相交格，含擦角。占据值 100 阻断，未知格透过并计数。 |
| A3 | 用 SciPy 线性和分配，以物理目标格为列，每车另有专属等待列。先最大化互异目标指派数，再最小化局部路径成本。平手依次优先早行、较小行列坐标和实目标。 |

[分配器入口](assignment.py) `action, audit = select_joint(observation, variant)` 接收 A1、A2 或 A3。先按未附加前车选择的基础掩码生成意向，保留在途任务。再按原车序应用 [C0 条件掩码](../../workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py)和最大参与规则，固定已准入的前缀。非法意向在必须等待时改为 WAIT，否则按本臂规则重选。A3 重算剩余行时要求当前行实际匹配。

## 读数

[compare.py](compare.py) 逐拍调用 `replay.verify` 精确核对原观测、路径否决、掩码、编码、A0 联合选择与效用，再用 `slot_mask` 复查四臂每一行。每拍 `slots` 记录候选，`robots[].base_legal` 为基础合法选择，`arms[].rows[].legal` 为当前前缀下的合法选择。非负值对应本拍候选索引，−1 为 KEEP，−2 为 WAIT。`historical_dispatch` 只记录历史派发选择，不能据此推断 Nav2 已接纳或成功。

- `totals.<variant>` 是按轮合计，`robots.<variant>.<robot>` 按车合计。带 `raw_` 的分配指标对应原始意向。`changed_vs_a0` 按拍计分歧，`rows_vs_a0` 按车行计分歧，`changed` 只计本臂准入导致的行变化。
- `available` 是基础可选边数，`eligible`、`empty`、`keep` 分别计可选行、无候选行和在途保留行。`raw_conflict_pairs` 按同格、端点、路线的优先级分类。`conflict_wait` 表示原有可选边但在已准入前缀下只能等待。`replacement`、`to_wait`、`from_wait` 分别表示换目标、转等待、从等待改为选点。
- `path_m` 只累计本地目标路径，`remaining_m` 另计接近点至共享前沿的剩余路径。`a0_utility_m2_per_sim_s` 用 A0 公式评估各臂已准入动作。跨拍累计是预测值之和，不能换算为实测里程、覆盖或增图。
- A2 的 `solver.rounds` 保存逐轮效用与评分，`blocked_rays`、`unknown_rays` 和 `unknown_cells` 按射线累计，未知格可重复计。`retries` 保存准入重选，A2 重选统计另带 `retry_` 前缀。A0 的 `joint_ms` 与其余臂的 `raw_ms`、`admission_ms` 只计选择及准入，受并发负载影响。

## 紧凑 Rooms 三车闭环

[封存入口](rooms_prepare.py) 按 [Rooms 原工单](../../local-runs/e03fix/transit.json) 固定 F0、C0、H1.1、ROS 直连传输、s04r07 场景及种子。[中央入口](rooms_hq.py) 只替换分配器。分配器 A0 对照沿用 r07、r08 的实测记录。`e05pilot` 的 A1/a1a/2026123801、A2/a2a/2026123802、A3/a3a/2026123803 仅供核对，不能复用。

仅对另行授权、登记的新轮次，设置新任务名 `task`、物理 ID `id`、会话号 `session` 及分配器 `variant`（A1、A2 或 A3）后执行。

```bash
batch="local-runs/$task"
mkdir -p "$batch/observe"
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output "/mnt/$batch/observe/build-placeholder.jsonl" --build-only
python3 -B tools/exp05/rooms_prepare.py "$id" --task "$task" --variant "$variant" --session "$session"
python3 -B tools/exp02/run.py --task "$task" run "$id"
```

等待原运行器退出并完成证据复制，再执行[运动与接触分析](../exp02/analyze.py)和[逐拍审计](audit.py)。

```bash
python3 -B tools/exp02/analyze.py --run "$batch/$id" \
  --calibration local-runs/e02cal/run-20261210-140904/summary.json \
  --output "$batch/analysis-$id"
bash net01/ros-python.sh -m tools.exp05.audit --output "$batch/audit" "$batch/$id"
```

仅复核已有记录时，直接指定新输出目录，按需传入已结束并已有分析汇总的轮次。

```bash
audit_out=$(mktemp -d local-runs/e05-audit.XXXXXX)
bash net01/ros-python.sh -m tools.exp05.audit --output "$audit_out" \
  local-runs/e03fix/r0{7,8} local-runs/e05pilot/{a1a,a2a,a3a}
```

审计核对实际消耗的工单、分配器、中央入口及掩码源码绑定。新臂用控制器实收的候选、任务状态和 PolicyTrace 中央格重算原意向、冲突、求解过程、重选与兼容选择，排除耗时字段。A0 引用已通过精确回放的离线结果。四臂均核对 701 维编码、槽位和条件掩码，不重发动作，不读 bag。

- `decisions[].raw` 来自选择器，`choices` 是 C0 准入结果。原 `traditional_real_decision.raw_choices` 已经过 C0。`dispatch` 再扣除 H1.1 暂缓，等待新鲜样本时可先预留令牌，实际请求须另查 `actions` 中的 UUID。
- `robots` 与 `totals` 分列选点、保留、等待、暂缓原因、请求、接纳和终态。用任务令牌、目标和 UUID 关联独立分析。终态计数跟随 HQ 实收结果，截止未收到结果记 `open_at_cutoff`，独立记录另见 `observer_outcome`。`motion_m` 来自独立模型轨迹，`active_s` 按 HQ 接纳至终态或截止累计。
- `timing` 汇总实跑分配与策略墙钟秒，新臂另列原求解和准入毫秒。覆盖、接触和租约穿越资格使用[原 Rooms 对照工具](../exp03/rooms_compare.py)及[闭环结果](../../results/exploration-exp05/README.md)。

## 三图闭环扩展

[多图封存入口](maps_prepare.py) 复用 `base26-v2` 场景、三车起点及各图种子。[中央入口](maps_hq.py) 固定 F0 前沿候选和 C0 联合准入，不启用紧凑 Rooms 专用的 H1.1 门洞租约。**分配器 A0** 是原联合收益率选择器，与 A1–A3 一样在每张图重新实跑。**传输 A0** 指 ROS 直连，四种分配器均使用它。

| 工单前缀 | `--reference` 与场景 | 可达自由格 / 面积 | 物理种子 / 网络种子 |
| --- | --- | ---: | --- |
| z | [h01 折线挡墙](../../local-runs/base26-v2/scenes/h01.json) · Zigzag-Baffle-Wide-v1 | 40,045 / 100.1125 m² | 1049898582 / 479204223 |
| w | [h02 宽门房间](../../local-runs/base26-v2/scenes/h02.json) · Rooms6101-Wide-v1 | 42,260 / 105.6500 m² | 1430640880 / 431753813 |
| p | [h03 侧龛柱廊](../../local-runs/base26-v2/scenes/h03.json) · [navmaps21 原世界](../../local-runs/navmaps21/maps/pillar-pocket-gallery/world.sdf) | 38,758 / 96.8950 m² | 1915211945 / 62770511 |

工单数字对应分配器编号。例如 [z0](../../local-runs/e05maps/audit/z0.json)、[w1](../../local-runs/e05maps/audit/w1.json)、[p2](../../local-runs/e05maps/audit/p2.json) 分别为三图首轮。覆盖分母按各图世界文件和三车出生坐标计算，栅格边长 0.05 m，初始偏航均为零。审计核对场景、起点、历史参考格数和边界连通性，增图与覆盖使用同一分母。

### 复现一轮

在已授权的新批次中，从项目根目录设置全新 `task`。每轮使用未用过的物理 ID `id` 和整数会话号 `session`，指定 `reference`（h01、h02 或 h03）与 `variant`（A0–A3）。本批 `e05maps` 的物理 ID 和会话号 2026123901–2026123912 仅供核对。原生接触录制器每个新任务目录构建一次。

```bash
batch="local-runs/${task:?}"
mkdir -p "$batch/observe"
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output "/mnt/$batch/observe/build-placeholder.jsonl" --build-only
```

每轮独立封存、串行运行，控制台输出写入本轮日志。

```bash
python3 -B tools/exp05/maps_prepare.py "${id:?}" --task "$task" \
  --reference "${reference:?}" --variant "${variant:?}" --session "${session:?}" \
  > "$batch/$id.prepare.log" 2>&1 &&
python3 -B tools/exp02/run.py --task "$task" run "$id" > "$batch/$id.run.log" 2>&1
```

在运行器退出、`post-exit/<id>/proof.json` 确认进程退出且证据复制完成后，执行[多图审计](maps_audit.py)。它调用原 EXP-02 分析，读取已关闭的 bag，计算三视图覆盖、增图和分配审计。审计与增图输出独占创建，保留失败记录。

```bash
python3 -B tools/exp05/maps_audit.py "$batch/$id" > "$batch/$id.audit.log" 2>&1
```

### 证据与解释

以下路径均相对本批 [任务目录](../../local-runs/e05maps/)。

- `execution.jsonl` 和 `driver-logs/` 记录运行状态与监测器输出。`ready/<id>.json`、`scenes/<id>.json`、`workorders/<id>.json` 保存源码绑定、场景和工单。
- `<id>/controller/allocation-events.jsonl` 和 `<id>/controller/policy-trace/` 保存每拍实收输入。审计对 A0 复算联合选择、效用和合法联合数，对 A1–A3 重算原意向和准入，再核对 701 维编码及掩码。三图没有 H1.1 的 `dispatch_choices`。在 `audit/<id>.json` 中，`dispatch` 对新目标只在令牌、位置及请求 UUID 匹配后填入候选索引，未发请求为 `null`。请求、接纳与动作终态分列。
- `observe/<id>.jsonl`、`observe/<id>.native.jsonl` 及其 `.stamps` 提供独立模型轨迹、ROS 与 Gazebo 原生接触证据。`analysis-<id>/summary.json` 报告各路资格、净空和动作结果。接触记录为零需结合监测完整性解读，最小底盘净空只反映车间距离。
- `post-exit/<id>/T95/` 保存 `central_merged`（中央收件）、`robot_received`（车端收件）、`local_union`（三车最新局部图并集）的曲线与结果。T90/T95 是从 G20 自主起点到首次质量合格且达到 90%/95% 的仿真秒数，主读数取中央图。末覆盖取最后合格样本。AUC 是 120 秒内覆盖曲线的时间平均值，要求整窗合格、起点有有效样本、相邻有效样本及末样本到截止的间隔均不超过 2 秒，否则记 `null`。
- `gains/<id>.json` 统计相邻 5 仿真秒且两端质量合格的团队新增和损失面积，不能归因到单车。每图每臂仅一个同种子窗口，只作图内先导比较。紧凑 Rooms 另列，不能据此给出跨图泛化排名。
