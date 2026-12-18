# EXP-04 前沿候选对照

从工作区执行 `cd -P MARL_NS3`，以下命令均在项目根目录运行。实验范围见[预登记](../../NEXT_STAGE_EXPLORATION_PLAN.md)。同一拍的三臂只改变 L5 候选生成。L6 仍用簇面积代理、原联合分配和 C0 协调，每车 5 槽、全队 15 槽。

## 离线回放

以下 Bash 命令使用新目录保存结果。历史输入是紧凑 Rooms 的 r06–r08、宽门 h02、柱廊 h03 和追加开发图 h01。

```bash
python3 -B -m unittest tools.exp04.test_frontiers
bash net01/ros-python.sh -m unittest tools.exp04.test_adapter tools.exp04.test_replay

cases=(local-runs/e03finish/r06 local-runs/e03fix/r0{7,8} local-runs/base26-v2/h0{1,2,3})
out=$(mktemp -d local-runs/e04-review.XXXXXX)
mkdir "$out/replay"
for case_dir in "${cases[@]}"; do
  bash net01/ros-python.sh -m tools.exp04.replay "$case_dir" \
    > "$out/replay/${case_dir##*/}.jsonl" || break
done
```

[replay.py](replay.py) 读取真实 PolicyTrace、HQ 收件、同伴掩码和 bag 中的活动路径。适用范围限于静态零偏航变换、三源图精确绑定、无 `action_rejected` 且证据完整的 V4 房间记录。逐拍要求 F0 观测全字段、活动路径检查、联合选择、掩码和编码完全一致。任一失败应单列该轮，不能将其当作通过。

所有输入均通过后再在同一终端执行

```bash
bash net01/ros-python.sh -m tools.exp04.compare --output "$out/comparison" --jobs 6 "${cases[@]}"
python3 -B tools/exp04/gains.py --output "$out/gains" "${cases[@]}"
```

[compare.py](compare.py) 逐拍为三臂创建独立分配器，复核适配后的 F0 和 F1/F2 共用的簇。每轮 JSONL 记录候选、去重、截断、路径否决与入选结果，JSON 汇总各阶段计数和耗时。可见格编号为该拍地图的 `行 × 宽 + 列`。反事实选择仅评价当拍候选，实际派发单列在 `historical_dispatch`。

## 候选如何产生

[adapter.py](adapter.py) 的 `install_allocator(allocator_class, variant)` 在原 `route_admission.install_allocator` 之后、0.25 m 圆盘膨胀封装之前接入。回放和 [Rooms 入口](rooms_hq.py) 共用该适配器，保留原共享及本地可达性、落点检查、接近点和路径否决。每拍 `exp04_candidates` 记录版本、分阶段计数和候选。

| 版本 | 检测和采样 |
| --- | --- |
| F0 | 原 `rl04_approach_v2`。 |
| F1 | [双波前](frontiers.py) 从本车种子四连通搜索自由格，将四邻未知侧边界按八邻聚簇。投影回相邻自由格，同一连通域按行列顺序去重，保留超过两格的簇，选最靠近簇中心的合法点。 |
| F2 | 沿用 F1 的簇。从边界和沿四方向向已知侧退 0.30 m 的可达安全点中，先选靠近中心的点，再选距已有点集最远的点。间距至少 0.25 m，每簇最多 8 点。按可见未知面积降序、路径成本升序排序，先给每簇一个代表，再填额外视点。 |

F2 在未膨胀的收件图上以零目标航向、激光纵向偏移 −0.064 m 投射 360 束射线，角度 0–6.28 rad。出界、障碍或未知格均截断射线，仅统计入格距离 0.12–10 m 的首个未知格，按格去重。盲区内遮挡也会截断。可见面积用于候选排序与离线预测。

## F2 射线加速与等价核对

首批回放和 f2a 使用[旧版射线实现](../../local-runs/e04pilot/f2a-src/tools/exp04/frontiers.py)，f2b 使用[加速版](../../local-runs/e04pilot/f2b-src/tools/exp04/frontiers.py)。[当前实现](frontiers.py#L136-L195)按分辨率与图宽缓存射线格偏移，按收件图内容、类型、形状和边距缓存加了占据边框的栅格，出界即截断。每个视点仍有 360 束，先检查每束前 48 格，未首击的束继续扫描全部余段。量程、盲区、遮挡、目标航向和可见格去重规则均保持原样。跨越分块边界的首击检查见[固定网格测试](test_frontiers.py#L73)。

加速版封存前，用 [f2a 原收件](../../local-runs/e04pilot/f2a/controller/policy-trace/)在同一进程内逐拍对照新旧 F2。两拍的可见格集合、原始候选与代价、完整观测和联合动作均一致。下表计时仅包含构建观测与联合选择，单位为墙钟秒。首批六轮离线用时仍引用当时的版本，不能用这两拍外推全窗加速比。

| 原拍 | 视点数 | 原始候选数 | 旧版用时 | 加速版用时 |
| --- | ---: | ---: | ---: | ---: |
| G25 | 156 | 226 | 2.1075 | 1.1509 |
| G30 | 558 | 936 | 5.5658 | 1.5176 |

## Rooms 封存和实测增益

[rooms_prepare.py](rooms_prepare.py) 由 [r07/r08 工单](../../local-runs/e03fix/transit.json) 派生单次工单，绑定场景 `s04r07`、物理种子 156453264、网络种子 1794020231 和本批源码。保留 A0、`nav_lease` 及原车端保护。F0 对照为 r07/r08。本批任务 `e04pilot` 的 [f1a / F1 / 2026123701](../../local-runs/e04pilot/ready/f1a.json)、[f2a / F2 / 2026123702](../../local-runs/e04pilot/ready/f2a.json)、[f2b / F2 / 2026123703](../../local-runs/e04pilot/ready/f2b.json) 均已使用，**不得复用这些 ID 或会话号**。最后一次复测独立封存，保留两版源码。核对 `f2a-src` 和 `f2b-src` 的 `tools/exp04/`，仅 `frontiers.py` 有变，适配器、HQ 入口和工单生成器一致。[复测结果](../../results/exploration-exp04/README.md#f2-最后复测)与首轮分列。

仅在获授权并另行登记闭环后，设置全新的 `task`、`id`、`session` 和所选 `variant`（F1 或 F2）。先在新任务的 `observe` 目录构建原生接触录制器，再逐轮封存、运行和分析。

```bash
mkdir -p "local-runs/$task/observe"
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output "/mnt/local-runs/$task/observe/build-placeholder.jsonl" --build-only

python3 -B tools/exp04/rooms_prepare.py "$id" --task "$task" --variant "$variant" --session "$session"
python3 -B tools/exp02/run.py --task "$task" run "$id"
python3 -B tools/exp04/gains.py --output "local-runs/$task/gains" "local-runs/$task/$id"
```

[gains.py](gains.py) 复用 [GZ01 指标](../../workspace/gz01/metrics.py)，仅在相邻决策相隔恰好 5 仿真秒且两端地图质量合格时，计算团队正确可达自由格的新增和损失面积。缺失、非相邻、质量未通过的窗口单列。按左闭右开窗口关联请求、活动目标和终态 UUID，重复进出逐次计数。该结果只描述实测团队变化，不能归因于单车或反事实候选。
