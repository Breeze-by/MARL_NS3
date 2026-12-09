# 阶段导航 v2 通信批次交接

这三个子目录保存实跑使用的批次脚本、启动包装和分析源码。目录名对应工作站的 `local-runs/<批次>/`。这些副本用于审查和恢复。脚本保留了工单与证据中的原始路径约定，实际执行依赖工作站上已绑定的输入和运行环境。 [发布说明](../../docs/releases/stage-v2-communication-v1.0.0.md) · [40 轮报告](../../results/navigation-stage-v2-communication/README.md) · [本机环境](../../docs/LOCAL_ENVIRONMENT.md)

| 批次目录 | 实际范围 | 驱动与产物 |
| --- | --- | --- |
| `stage-v2-transport` | 宽门房间单种子四路接线验收，含首次 A0 启动超时和同种子后继工单 | `smoke.py`、`a0_successor.py`、`plot_trial.py` |
| `stage-v2-transport-five` | 简单规则，五组种子 × 四路 | `batch.py` 串行执行，`plot_multi.py` 验证和汇总逐轮 T95 |
| `stage-v2-transport-ppo` | 固定 PPO v1.1.0，沿用相同五组种子与每组顺序 | `batch.py` 串行执行，`ppo_runtime_evidence.py` 核对推理，`compare_policies.py` 对齐两批、统计路程并绘图 |

## 运行与数据位置

- 运行入口由 [通信域与时序合同](../../net01/navigation_stage/four_transport_contract.py)、[确定性选点入口](../../net01/navigation_stage/four_transport_plain_bootstrap.py)、[固定 PPO 入口](../../net01/navigation_stage/four_transport_ppo_bootstrap.py) 和 [共同 SLAM 入口](../../net01/navigation_stage/four_transport_slam_launch.py) 组成。当前四路包装对应已验收的 `Rooms6101-Wide-v1`。
- 本机批次目录内的 `PLAN.json` 是预登记工单，`RESULTS_PLAN.json` 记录实际解析到的物理尝试，`execution.jsonl` 记录启动、关闭及可能的失败。各轮 `post-exit/<工单>/` 保存 `row.json`、`proof.json`、`runtime-witness.json`、通信记录和三视图覆盖结果。Gazebo 轨迹在物理工单目录的 `trajectories.csv`。
- 恢复批次时保留原有目录名和权限。驱动复用本机 `q418` 的四路工单模板及收尾检查，`rp22` 的传输预检，`base26`、`base26-v2`、`base26-ppo` 和 `rc24` 的导航及策略验收工具。还需要原 ROS rootfs、机器人构建、native ELF/库、Gazebo 步进插件和时钟见证程序。原工单、原始包和构建留在对应工作站。 [归档与恢复说明](../../archive/README.md)

已归档的两个正式批次可在原工作站按以下命令离线重算。输出目录为同批次下的新目录。

```bash
python3 -B local-runs/stage-v2-transport-ppo/compare_policies.py \
  --simple-plan local-runs/stage-v2-transport-five/RESULTS_PLAN.json \
  --ppo-plan local-runs/stage-v2-transport-ppo/RESULTS_PLAN.json \
  --output-directory local-runs/stage-v2-transport-ppo/handoff-review
```

后续新实验使用新的任务目录和预登记工单，保留原批次的种子、运行结果和失败记录。任务指标仍采用中央质量有效 T95。各条件须核对实际加载的导航配置、停止证据以及跨域共享图下行与 Nav2 路径上行。 [对照设计与证据边界](../../docs/COMMUNICATION_CAUSAL_REVIEW.md)
