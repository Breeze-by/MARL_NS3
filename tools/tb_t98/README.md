# Waffle 导航底座 v3.0.0

[v3 工单模板](../../inputs/navigation-stage-v3/template.json)仅保留建单输入，初始执行权限关闭。新工单使用 `tools.tb_t98.baseline`。固定 **F1 双波前检测、A2 效用衰减分配、C0 路线准入与任务保持**，三车使用 ROS 直连。工单里的传输条件 `A0` 指直连，目标分配器始终为 `A2`。本版不加载通行预约算法。旧的 `tools.tb_t98.batch` 保留供历史复现。

[发布说明](../../docs/releases/navigation-stage-v3.0.0.md) · [入口源码](baseline.py) · [本机环境](../../docs/LOCAL_ENVIRONMENT.md)

新任务只记录中央首次通过地图质量检查且正确覆盖达到 95% 和 98% 的仿真用时。**T95 只记时，T98 触发正常收尾。** 同一张图可同时命中两项。自主从 G20 开始，未达 T98 时最迟在 G140 结束探索，安全保护随时优先。停稳和动作闭合另行核验。

独立评价器按中央实际收到的每张 `/merge_map` 判定，达到 T98 无需等到下一个分配点。中央每 5 仿真秒统一检查任务，忙车保持（KEEP），仅为空闲车选点或等待（WAIT），各车 Nav2 持续执行。

## 查看参数

从项目根目录运行以下命令。它不会创建任务目录或启动 Gazebo。

```bash
python3 -B -m tools.tb_t98.baseline --help
```

### 离线验证

从项目根目录运行定版入口测试，核对配置限制、绑定和停机证据。

```bash
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest -v tools.tb_t98.test_baseline
```

以下原有测试还需本机 ROS 环境与 `local-runs/tbfinal16` 的历史记录。两组检查均不启动仿真。

```bash
bash net01/ros-python.sh -m unittest tools.tb_t98.test_thresholds tools.tb_t98.test_audit \
  tools.tb_t98.test_runtime tools.exp08.test_stop_barrier
```

## 准备并运行

先核对[运行依赖](../../docs/LOCAL_ENVIRONMENT.md)和本机资源。以下示例从工作区进入项目物理路径。获得仿真任务授权后，用未占用的短任务名、登记的物理种子与新会话号替换环境变量。地图标识 `b1f1a2` 表示单车宽度瓶颈图的三车探索。

```bash
cd -P MARL_NS3
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m tools.tb_t98.baseline --task "${TASK:?}" plan \
  --case b1f1a2 "${PHYSICS_SEED:?}" "${SESSION:?}"
```

核对 `local-runs/$TASK/plan.json` 的工单版本、地图、配置、种子与会话。以下命令会实际启动下一轮。

```bash
python3 -B -m tools.tb_t98.baseline --task "${TASK:?}" run --limit 1
```

- `plan` 只建新目录、核验所选场景、构建接触观察器和封存输入。可重复指定 `--case 标识 物理种子 会话号`。任务名以 `tb` 开头，全长 3–12 位，只用小写字母、数字和短横线。种子和会话号均取 1–4294967295。同一批次内标识、会话号各自唯一。
- 标识由[地图代码](../../results/tb-final/protocol.md#地图与种子)、序号 1–99 和固定后缀 `f1a2` 组成。定版入口拒绝其他组合或旧版清单。地图与原生种子沿用[十图工单](../tb_final/batch.py)。序号只用于区分工单，改变物理种子要改第二个参数。
- `run` 默认串行执行下一轮，`--limit N` 最多执行 N 轮。已有启动记录不会再次放行。异常时检查原始记录和进程退出状态，保留失败，不自动补跑。运行期间不并发启动其他仿真或读取活动录包。

## 核对结果

定版工单记录 `baseline=waffle-f1-a2-c0-v1`、`stop_revision=t98-spin-exit-v1`。任务目录内的停机补丁检查 T98 请求、同一会话和同一控制器的退出证据。在下一拍仍等待分配回执时，只有确认控制器已停止派发且未超时，才撤销该等待。相应见证写入进度记录的 `retired`。提前停机没有撞上分配边界时该字段可为空。原时钟保护、车辆实际停稳、动作闭合与记录复制检查保持不变。

在 `local-runs/<任务名>/` 查看 `execution.jsonl` 的宿主状态、`progress.jsonl` 的逐轮判定和 `audit/<标识>.json` 的审核结果。覆盖用时在 `coverage.T95_s`、`coverage.T98_s`，未命中留空。满预算未达、无质量有效样本、启动失败和保护中断分列。新任务不统计 T90、末覆盖或 AUC。

[在线判定](runtime.py)和[离线审计](audit.py)共用[阈值逻辑](thresholds.py)，核对中央原始收件的序号、回调时钟与质量有效性。仿真参考真值不传入策略。原宿主可能把提前结束记为 `STOPPED_WITH_CLOSURE`，须另核对宿主退出码、实际自主时段、原始停止与归档证明、分配动作和接触记录，最终以 `observed_window_qualified` 为准。两路接触监测资格独立报告，监测缺口不能解释为无接触。

明确复现历史[四图](../tb_compare/README.md)、[十图](../tb_final/README.md)或执行[固定通行专项](../../results/tb-passage/protocol.md)时，沿用原工单及其时长和统计口径。

## 首轮停机验证

以下是定版前的 T98 停机证据，沿用当时的入口。2026 年 12 月 17 日，[单车瓶颈图 b1f1a2](../../local-runs/tb98pilot/workorders/b1f1a2.json) 使用 F1 + A2 + C0。[中央收件记录](../../local-runs/tb98pilot/b1f1a2/t98-online.json)给出 T95 为 12.67 秒、T98 为 38.34 秒。再过 0.01 仿真秒即[结束自主](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15347)，比 120 秒上限少用 81.65 秒。三车在 [G60.20](../../local-runs/tb98pilot/b1f1a2/events.jsonl#L15885) 确认停稳，距自主起点 40.20 秒。全程 7 次分配、[8 个请求闭合](../../local-runs/tb98pilot/b1f1a2/result.json)，其中 6 个成功、2 个在途目标在收尾时取消。双源接触监测合格，未见非地面接触。[原始退出证明](../../local-runs/tb98pilot/post-exit/b1f1a2/proof.json)保留提前结束的事实。[独立审计](../../local-runs/tb98pilot/audit/b1f1a2.json)和[进度表](../../local-runs/tb98pilot/progress.jsonl)按新规则判为合格，不计入旧版 120 秒完整窗口或算法排名。

首次离线审计读取路径时[类型报错](../../local-runs/tb98pilot/b1f1a2.audit.log)。保留[源码快照](../../local-runs/tb98pilot/b1f1a2-src/tools/tb_t98/audit.py)，[本轮修正副本](../../local-runs/tb98pilot/audit_path_fix.py)只将场景和工单的读取路径转换为 `Path`，使用同一次实跑的归档[完成复核](../../local-runs/tb98pilot/b1f1a2.audit_path_fix.log)。
