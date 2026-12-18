# EXP-03 路径协调试验入口

本入口复用 EXP-02 的 ROS 直连 A0 运行器、独立 Gazebo 真值和接触记录器。先用固定任务验证路径协调和实际放行，再按阶段门进入探索实验。普通导航、固定任务原入口、机器人及 Nav2 参数使用既有版本。 [阶段计划](../../NEXT_STAGE_EXPLORATION_PLAN.md) · [协调设计](../../docs/EXP01_COORDINATION_DESIGN.md)

## 闭环工单

S01 沿用 EXP-02 `s01sv4` 的十字地图、起点、三车 G25 接近目标、两车 G55 穿越申请、端点矩形和 G20–140 窗口。固定物理种子 `1008832943`、网络种子 `818420037`。主要对照为同种子的 `s01sv4r01` 同发。`s01wv4` 的定时错开用于比较既有完成行为，运行控制组仍采用双 G55 释放。本试验改变的是目标进入 Nav2 前的资源准入和真实离区确认。 [历史工单与种子](../../results/exploration-exp02/replay-inputs.json) · [专项历史结果](../../results/exploration-exp02/README.md)

| 检查项 | 首轮闭环验收 |
| --- | --- |
| 计划到执行 | 记录两个意向、等候、授权顺序和各自唯一原 Nav2 动作 UUID。两个过路目标均实际进入保护区并离开。 |
| 放行 | 后车目标的授权需有前车最新运行位姿和保守足迹离区证据。由独立真值复核两车实体共占时长、进出时间及最小间距。 |
| 完成 | 两个穿越动作到达各自目标，同时核查原动作、安全停机及清理证明。单独列出目标终态和物理离区。 |
| 评价资格 | 保持原完整窗口、动作、时钟和传感器资格口径；接触证据按车身探头和 Gazebo 全碰撞体来源分别列出。原闭合与零匹配 CLI 辅助复核分别记账。 |
| 风险处置 | 一旦发现协调导致越界、实证接触或阻塞无恢复，保留该次尝试和失败原因，在扩大试验前查明。 |

离散顶点、反向边和目标持续占用由独立算法试验验证。固定工单使用原 Nav2 执行动作，自主局部避障和恢复仍由原系统执行。通过此工单只能确认明确道路资源的预约和执行节拍。精确跟踪离散时空点、任意地图的近段通行和动态重规划有各自的闭环验收门。 [Silver 原文](https://ocs.aaai.org/Papers/AIIDE/2005/AIIDE05-020.pdf) · [CBS 原文](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf)

S02 复用 `n3r` 的 0.90 m 侧袋窄道及九个原端点，物理种子 `1392729017`、网络种子 `1961763301`。把 `tb2` 返回及最后两段的申请下界从 G95/G110/G125 提到 G75/G95/G110，留出实际等待后完成的时间。资源按三条链授权，依次是目标 `2,4`（`tb2` 进道及进入侧袋）、`5,6`（`tb1` 东穿）、`7,8,9`（`tb2` 返回及西穿）。在道内阶段达到中间目标时继续持有资源。需同时报告东、西端整车离区以及九个动作的真实终态。历史 `n2r` 的终点成功但仍占道是禁止放行的回归例。 [历史配对与复现材料](../../results/exploration-exp02/README.md#收尾批次)

S07 复用 `d7cr` / `d7dr` 两组同种子、同速度中继、同 G55/G65 申请工单。延迟臂绑定 `tb1` 已接受的原导航 UUID，在 G59.5–69.0 抑制该动作的运动输出。分别记录抑制解除、实际离区、租约交还、后车请求及实际入区。延迟臂需观测到 G69 后的继续等待，两臂均须完成穿越并保持零共占。 [既有干预参数和数据](../../results/exploration-exp02/closeout-s07.json)

S07 恢复补测保留相同的速度抑制。在原 UUID 已取消或中止、A0 明确收了该终态、独立动作句柄已经退出，且新鲜运行位姿确认原持有者是唯一占区车时，G85–105 允许同一租约内派发一次新的清空目标。预置东侧目标 `(1.12, 0.06)`，从预验证的端点区内经原地图与动作门选择可执行位置。原先已清空时跳过补测目标。清空目标拒绝、位姿过期或结果仍不能确认防护区实际为空时保留原占用。 [恢复适配](recovery_bootstrap.py) · [实际恢复工单](../../local-runs/e03c1/workorders/d4.json)

压力工单保留 G59.50–69.00 的 9.50 s 抑制。为独立验证取消后的恢复，在 G70–71 的窄窗口仅对已登记且确在执行的原动作 UUID 发一次标准取消。触发还要求已观测到进区、位姿在解除抑制后且持有者是唯一占区车。原始取消结果、A0 终态回执和新清空动作分别记录。 [故障注入入口](recovery_fault_bootstrap.py) · [压力工单](../../local-runs/e03c1/workorders/d5.json)

C2 使用 `intersection_workorder.py --variant C2` 生成 S01 同工单的计划。CBS 对单位时间边、等待、顶点冲突、反向边冲突和持续目标占位求解。最小总代价的证明范围为给定的离散图和时域，预算耗尽另记。此图的两个最优放行顺序同为总代价 5，默认冲突分支平手规则得到 `tb2 → tb1`。执行器按求解顺序复用与 C1 相同的资源准入、Nav2 UUID 和停止链。 [CBS 原文](https://tzin.bgu.ac.il/~felner/2015/CBSjur.pdf) · [离散求解器](cbs.py)

## 工作站重放

使用新的任务目录、会话号和物理 ID。先按 EXP-02 的步骤在对应 `observe/` 目录构建原生接触监听器。以下以相同种子的 S01 为例。S02 改用 `counterflow_workorder.py`，S07 仍用 `intersection_workorder.py` 并输入对应的有、无速度抑制工单。

```bash
python3 -B tools/exp03/intersection_workorder.py \
  local-runs/e02v4/workorders/s01sv4.json local-runs/e03replay/i1-input.json
python3 -B tools/exp03/prepare.py --task e03replay i1 \
  --scene local-runs/e02v4/scenes/s01sv4.json \
  --workorder local-runs/e03replay/i1-input.json \
  --session 2026123201 --native-seed 818420037 --native-contacts
python3 -B tools/exp02/run.py --task e03replay run i1
python3 -B tools/exp03/analyze.py --run local-runs/e03replay/i1 \
  --reference local-runs/e02v4/s01sv4r01 \
  --calibration local-runs/e02cal/run-20261210-140904/summary.json \
  --output local-runs/e03replay/analysis-i1
```

等原运行器关闭后再读取 bag。运行中可读独立 JSONL 和控制器事件。每轮可用于比较的窗口、接触流及原始停止资格由事后证据决定。 [构建接触监听器](../exp02/README.md#在绑定工作站重放) · [EXP-03 结果](../../results/exploration-exp03/README.md)

### 直接 FollowPath 工单

`follow_path_workorder.py` 可生成 S01 直线路径，`--variant C2` 使用 CBS 先行顺序。`follow_path_prepare.py` 使用同一原运行器的封存参数，增加按动作类型独立登记及停机监督。用 `follow_path_evidence.py` 把实际 ROS 动作状态与 A0 记录、物理观察对齐。每次封存路径变更都使用新工单和会话号。 [封存与证据入口](follow_path_prepare.py) · [实例工单和现场记录](../../results/exploration-exp03/follow-path.md)

Rooms H1.1 使用 `rooms_prepare.py` 封存只在 ROS 直连 A0 下启用的工单，原 EXP-02 启动器负责运行与收尾。`rooms_hq.py` 和 `rooms_launch.py` 分别接入原探索任务生命周期和三台车的速度出口。同一世界的平行车道用于停止和定位标定，由 `check_rooms_calibration.py` 联合底盘消费日志及独立观察器核验。配对探索用 `rooms_compare.py` 汇总同种子的覆盖率、路程、独立门洞占用及原 UUID 的放行证据。 [Rooms 原始记录与执行条件](../../results/exploration-exp03/follow-path.md#紧凑-rooms-场景)

[Rooms 补测工单](../../local-runs/e03fix/transit.json)在 `rooms.execution=nav_lease` 下显式启用两个开关。两者均限于 G25 至 G140 之前的探索派发窗口。 [断续停车修复与实测](../../results/exploration-exp03/follow-path.md#rooms-断续停车修复)

- `fresh_dispatch` 在需预约且暂缺三车共同位姿时保留原 F0 目标和令牌，最迟到下一决策时刻（间隔 5 仿真秒）或窗口结束。派车前须收到决策后的双源位姿，样本年龄不超过 0.12 仿真秒，两源位置差不超过 0.06 m。申请车须静止（线速 ≤ 0.02 m/s，角速绝对值 ≤ 0.08 rad/s），再核对门洞、邻车、目标与 Nav2 就绪状态。超时即撤销未发送的预约。
- `local_transit` 将动态 TF 订阅深度从 30 改为 3。中央许可暂缺时，仅允许已在有效普通许可下转发过的同一 `NavigateToPose` UUID 继续使用单一执行中的路径控制器，距上次许可签发须小于 5 仿真秒。车心到门洞及两侧停车区的最小距离须大于 `0.31 + 0.12 + 0.12 + 0.30 × 位姿年龄（仿真秒）` 米。实时 TF、里程计、速度上限（0.26 m/s、1.0 rad/s）、A0 和底盘消费检查仍生效。近区、租约动作和恢复动作均不可借此放行。

离散求解和离线证据测试可直接运行。清空、压力取消和 F0 接缝测试使用定版 ROS Humble Python 环境及测试替身，不会启动 Gazebo。

```bash
python3 -B -m unittest tools.exp03.test_planning tools.exp03.test_cbs tools.exp03.test_analyze
bash net01/ros-python.sh -c 'import sys, unittest; sys.path.insert(0,"/mnt/net01/room_coordination"); unittest.main(module=None,argv=["unittest","tools.exp03.recovery_test","tools.exp03.recovery_fault_test","tools.exp03.exploration_test"])'
```
