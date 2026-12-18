# EXP-06 复现和审计

从工作区执行 `cd -P MARL_NS3`。以下命令在项目根目录运行。[预登记](../../docs/EXP01_EXPERIMENT_PROTOCOL.md#exp-06-单种子配对)固定每图一组起点与种子。[结果](../../results/exploration-exp06/README.md)仅作图内配对描述。

## 地图和工单

开发图 z、w、p 直接引用 [EXP-05 三图四臂](../../results/exploration-exp05/maps.md)。下列五图固定原 F0+C0、ROS 直连 A0 传输及网络种子 2026124100。工单首字母为地图，数字 0、2 分别选择分配器 A0（联合收益率）、A2（效用衰减）。两臂通过同一个[中央入口](../exp05/maps_hq.py)，均不使用紧凑 Rooms 的 H1.1 租约。

| 组别与场景 | 可达自由格数 | 面积 m² | 物理种子 |
| --- | ---: | ---: | ---: |
| 正式 [o 错位房间](../../local-runs/e06maps/fixtures/o/qualification.json) | 38,492 | 96.2300 | 2026111905 |
| 正式 [x 交叉走廊](../../local-runs/e06maps/fixtures/x/qualification.json) | 11,991 | 29.9775 | 2026111905 |
| 正式 [r 环廊房间](../../local-runs/e06maps/fixtures/r/qualification.json) | 40,707 | 101.7675 | 1414454988 |
| 留出 [h 开放厅](../../local-runs/e06maps/fixtures/h/qualification.json) | 46,782 | 116.9550 | 2026124101 |
| 留出 [b 带避让位的单车瓶颈](../../local-runs/e06maps/fixtures/b/qualification.json) | 30,062 | 75.1550 | 2026124102 |

[地图工具](fixtures.py) 按 0.05 m 栅格核对场景、起点、边界连通性、不同净空下的连通分量和其他车辆静止时的起步空间。b 另查瓶颈连通性、通过线和避让位的几何条件。静态合格不能证明车辆实际完成穿越或让行。

## 新批次复现

仅在另行获准后使用新的短任务名 `task`，每轮另设未使用的整数会话号 `session`。保留原任务 `e06maps` 的工单、日志和失败记录。地图工具默认写入原批次，以下命令显式将新资格文件写入新目录，确保工单绑定的场景路径正确。

```bash
batch="local-runs/${task:?}"
mkdir "$batch" && mkdir "$batch/observe"
python3 -B - "$batch" <<'PY'
import sys
from tools.exp06 import fixtures
fixtures.FIXTURES = fixtures.ROOT / sys.argv[1] / 'fixtures'
for key in (*fixtures.ORIGINALS, *fixtures.HOLDOUTS):
    fixtures.qualify(key)
PY
bash net01/ros-python.sh /mnt/tools/exp02/native_contacts.py \
  --output "/mnt/$batch/observe/build-placeholder.jsonl" --build-only
```

按 `o0 x2 r0 o2 x0 r2 h2 b0 h0 b2` 逐轮设置 `id` 和 `session`，串行执行。每轮[封存](prepare.py)后由[原运行器](../exp02/run.py)启动。若自主窗口开始前启动失败，登记原失败后可保留种子与配置、在 ID 后加 `r` 并使用新会话号补一次。达标失败不补跑。

```bash
python3 -B tools/exp06/prepare.py "${id:?}" --task "$task" --session "${session:?}" \
  > "$batch/$id.prepare.log" 2>&1 &&
python3 -B tools/exp02/run.py --task "$task" run "$id" > "$batch/$id.run.log" 2>&1
```

待运行器退出，`post-exit/<id>/proof.json` 确认所有写入进程已退出且证据复制完成后，再运行[审计](audit.py)。只对没有现成审计和增图输出的已结束工单执行，输出采用独占创建。

```bash
python3 -B tools/exp06/audit.py "$batch/$id" > "$batch/$id.audit.log" 2>&1
```

## 核查现有结果

本批次按上列顺序使用会话号 2026124001–2026124010。[h0 启动失败](../../local-runs/e06maps/h0/launch.log#L326-L327)，保留 `UNQUALIFIED_PRESERVED`，未进入自主窗，不分析其 bag。b2 结束后按原种子和配置补跑 [h0r](../../local-runs/e06maps/ready/h0r.json)（2026124011）。开放厅配对采用 h0r 和 h2。11 次物理尝试中 10 次有完整窗口，接触监测单独查资格，o2 的 ROS 记录与 h0r 的两路记录均有缺口。

已有证据可直接只读查阅，无需再次发车。下表路径相对[批次目录](../../local-runs/e06maps/)。

| 路径 | 核查内容 |
| --- | --- |
| `execution.jsonl`、`ready/<id>.json`、`workorders/<id>.json` | 实际尝试、运行资格、代码绑定、地图和种子。 |
| `<id>/controller/allocation-events.jsonl`、`<id>/controller/policy-trace/` | [原审计器](../exp05/audit.py)按实收候选、中央栅格和状态重算选择，核对 701 维编码、条件掩码、预留令牌与 Nav2 请求 UUID。 |
| `analysis-<id>/summary.json`、`observe/` | 独立轨迹、三车里程、车间底盘净空、ROS 和原生接触监测资格，缺口单列。 |
| `post-exit/<id>/T95/` | [三视图](../analyze_t95_views.py)的中央合并、车端收件和最新本地图并集曲线。T90/T95 从 G20 算到首个达标且质量合格的样本，末覆盖取 G140 及以前最后一个合格样本。 |
| `audit/<id>.json`、`gains/<id>.json` | 逐拍分配、分车执行和[相邻五秒增图](../exp04/gains.py)。终态按中央实际回执统计，截止未收到结果单列。增图要求两个端点质量合格，只描述团队变化。 |

覆盖 AUC 按[原规则](../exp03/rooms_compare.py)取 120 秒时间平均值。必须具备完整窗口、有效起点和连续有效样本，相邻保持间隔及末点至截止均不得超过 2 秒。缺值保留为 `null`，三个视图各自计算。
