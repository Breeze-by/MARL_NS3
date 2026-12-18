# EXP-08 四图历史路线筛查

**优先核对双环办公室 d3f1a1 的 G40，不建议据此直接追加实跑。** 这是唯一两种协调方式都能安排、两车也都登记为对边进出的机会。后车路线接近资源中线，前车斜切两个角。现有样本中没有找到两车都居中直穿且双方都能安排的场景。

## 哪些地图有机会

从 27 个可评价窗口取得 492 拍可核实回放。48 拍形成有方向的共享区，25 拍进入求解。C1 有 11 拍、C2 有 12 拍通过等待位和派发检查。表中均按拍计。**可执行**指当拍能排出一份符合条件的预约，历史 C0 并未执行预约。所有结果仅供选场景，严格交接计数和正式放行条件不变。

| 地图 | 分配 | 窗 | 回放拍数 | 有机会 | 进入求解 | C1 可执行 | C2 可执行 | 主要限制 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| d 双环办公室 | A1 | 4 | 86 | 8 | 5 | 2 | 2 | 共同位姿缺失、区域未清空和等待位阻路 |
| d 双环办公室 | A2 | 3 | 65 | 7 | 4 | 2 | 2 | 3 拍共同位姿不可用，两臂可执行的时刻仅重合 1 拍 |
| r 环廊房间 | A1 | 3 | 63 | 3 | 2 | 0 | 0 | 等待位未证实空闲或阻路 |
| r 环廊房间 | A2 | 3 | 65 | 7 | 4 | 2 | 2 | 3 拍共同位姿不可用，2 拍等待位未证实空闲 |
| o 错位房间 | A1 | 4¹ | 71 | 8 | 5 | 4 | 4 | 2 拍共同位姿不可用，唯一可对比反序的机会很晚 |
| o 错位房间 | A2 | 3 | 69 | 6 | 1 | 1 | 1 | 3 拍多车已在途，2 拍竞争路线未解决 |
| h 开放厅 | A1 | 3 | 33 | 6 | 3 | 0 | 1 | C1 的 3 个等待位均未证实空闲，C2 换序后有 1 个可用 |
| h 开放厅 | A2 | 4 | 40 | 3 | 1 | 0 | 0 | 2 拍共同位姿不可用，1 拍等待位未证实空闲 |
| 合计 | | 27 | 492 | 48 | 25 | 11 | 12 | 两臂共同可执行 10 拍 |

¹ [o3f1a1 第 3 拍](../../local-runs/tbfinal16/o3f1a1/controller/allocation-events.jsonl#L12165-L12186)在 G35 收到的共享导航图时间戳为 33.6，三张本地图时间戳为 34.6、34.0、34.8。按[原工具的三源绑定](../../tools/exp04/replay.py#L247-L268)无法匹配，回放在此处停止。只纳入已核实的 G25、G30，均无机会。后 21 拍未纳入，不能按零机会处理。其余 26 窗完成整窗重建。

## 最有用的历史工单

| 工单、时刻 | 顺序与登记方向 | 可用性与角点风险 |
|---|---|---|
| [d3f1a1](../../local-runs/tbfinal16/audit/d3f1a1.json) G40 | 两臂均为 tb2 东→西，tb3 东→西 | tb2 已在途，tb3 等待位置与进路相距 2.325 米。距 G140 还有 100 秒。后车靠中线，前车擦东南和西北角。 |
| [r2f1a2](../../local-runs/tbfinal16/audit/r2f1a2.json) G45 | 两臂均为 tb1 西→北，tb3 南→北 | 较早的 A2 机会，等待间距 0.946 米。前车西入取点低于南边 0.228 米，后车北出取点距侧边仅 0.099 米。 |
| [o4f1a1](../../local-runs/tbfinal16/audit/o4f1a1.json) G115 | 两臂均为 tb2 北→东，tb1 西→东 | 后车出入口投影均在边内。前车转弯，东出取点距角点投影 0.097 米，最多还剩 25 秒。 |
| [d4f1a2](../../local-runs/tbfinal16/audit/d4f1a2.json) G110 | 仅 C2，tb3 北→南，tb2 北→南 | C1 要求 tb3 等待，间距仅 0.600 米。C2 可排但 tb2 南出取点偏出西边 0.088 米，原窗离 T98 只剩约 25 秒。 |

[d3f1a1 原工单](../../local-runs/tbfinal16/ready/d3f1a1.json)的物理种子为 560183584。G40 资源在 x = −0.122 至 0.387、y = −2.939 至 −2.160 米。按登记算法从路线两端向内找最后一个中心距边界超过 0.31 米的点。tb3 两端 y 均为 −2.575，距较近侧边 0.364 米。tb2 两端 y 分别为 −3.078、−2.069，分别越出南边 0.139 米、北边 0.091 米。这里度量的是路线中心沿登记边的投影位置，不能当成实际车身净距。两车原 C0 动作分别在 G52.17、G70.87 成功，无法据此推断让后车等待后还能按同一路线通过。

## 同一拍会不会换序

25 拍求解均为双车。18 拍有一名参与者已在途，两种求解都让在途车先行。另 7 拍两名参与者都可以重新排序，C1 和 C2 给出相反的先后次序。第三辆车即使在途，只要不参加本资源，也不计入这两车的承诺。

- **共同可执行且换序仅 1 拍。** [o1f1a1 G130](../../local-runs/tbfinal16/audit/o1f1a1.json) 的 C1 让 tb1 先行，C2 让 tb3 先行。tb1 西→东，路线中心距南边约 0.013 米，tb3 北→东。距上限只剩 10 秒，适合离线检验顺序差异，难以观察完整交还。
- **单臂可执行 3 拍。** d1f1a2 G85 仅 C1 能排，换序后等待车至进路仅 0.588 米。h4f1a1r G40 和 d4f1a2 G110 仅 C2 能排，前者 C1 未能确认等待位空闲，后者间距不足。其余 3 拍两种顺序都被拦下。

[两车均空闲的原测试](../../tools/exp08/test_coordinator.py#L114-L152)中，C1 让 tb1 优先，C2 让 tb2 优先。tb1 已在途时两者都让 tb1 优先。[当前求解图](../../tools/exp08/solver.py)把每辆车的私有进路和出口各缩为一条边。在途车从第 0 步占据唯一共享节点，双车中另一辆只能排第二。两车都空闲时先后互换仍可具有相同的离散总代价，无法据此判断实际等待、通行时间或求解器优劣。

## 判读方法

- [十图确认](../tb-final/attempts.csv)中 d、r、o、h 四图共有 34 次 F1+A1/A2+C0 尝试。7 次启动失败排除，27 个可评价窗口都通过原有双源监测。h4f1a1 仅计合格后继 h4f1a1r。原有 621 拍中，16 个窗口重算得到有效 T98，剔除其后的 108 拍，理论上剩 513 拍，再扣除上述 21 拍证据缺口。这里的 G 是原始仿真时钟，G20 起自主探索。
- 一拍内按[原路线冲突几何](../../tools/exp08/geometry.py)检查至少含一条新派发意向的车对。存在可登记的进出口和资源矩形计一次机会。只统计已有选点与在途路径，两个都在途的车无法在这一拍重新排队。相邻两拍可能涉及相同路线，不能当成独立试验。
- [离线筛查](../../tools/exp08/explore_screen.py)用两种求解器分别重放同一拍。仅当 [schedule](../../tools/exp08/coordinator.py#L443-L533) 返回非空 `proposed_order` 才计为可执行。要求共同位姿可用、资源区空闲、等待位已知且车辆已静止、等待车与先行路线的距离至少为 0.74 米。顺序可解仍可能在停车检查中被拒绝。
- 每拍从原 C0 状态独立开始，不继承假设中的租约，也不模拟后续 Nav2 重规划。[在线登记](../../tools/exp08/geometry.py#L35-L53)依据路线中心与 0.31 米边界，[严格交接](../../tools/exp08/passage_audit.py#L156-L173)核实入区前一帧、首次及确认清空两帧的实际车身四角。[压力先导](pressure.md)已展示过斜过角点时清空成立、方向核实仍失败的情况。

## 离线复现

从实际 Git 根目录运行。按[十图确认逐轮表](../tb-final/attempts.csv)选取可评价工单，先用 [check_exit](../../tools/tb_compare/audit.py#L18-L29) 核对退出与复制证据，再根据[中央原始收件](../../tools/tb_t98/thresholds.py)重算截点。T98 仅用于限定此次筛查区间，不改写历史成绩。回放工具会校验整窗，筛查只接收 G20 到首次有效 T98 之间的拍次，未达到时保留至 G140。原始中央地图只供离线确定截点，未用于生成路线。

```bash
set -eo pipefail
tmp=$(mktemp -d)
awk -F, '$5~/^[droh]$/ && $8~/^F1/ && $10=="True"{print $3}' \
  results/tb-final/attempts.csv >"$tmp/names"
bash net01/ros-python.sh - $(cat "$tmp/names") <<'PY' >"$tmp/cut"
from tools.tb_compare.audit import ROOT, read, check_exit
from tools.tb_t98.thresholds import audit_capture, load_ready_reference
from pathlib import Path
import sys
for name in sys.argv[1:]:
    case = Path("local-runs/tbfinal16") / name
    check_exit(case)
    ready = read(case.parent/"ready"/f"{name}.json")
    result = audit_capture(case/"central-map-capture", load_ready_reference(ready, ROOT))
    assert result["quality_valid_samples"] > 0
    print(name, result["T98_s"])
PY
bash net01/ros-python.sh -m tools.exp08.experiment_replay --routes \
  $(grep -vx o3f1a1 "$tmp/names") >"$tmp/routes"
# 单独处理 o3f1a1。仅当确认报错是上文 G35 三源绑定缺失时保留前两拍。
if ! bash net01/ros-python.sh -m tools.exp08.experiment_replay --routes o3f1a1 \
  >"$tmp/o3-partial"; then
  test "$(wc -l <"$tmp/o3-partial")" -eq 2
fi
cat "$tmp/o3-partial" >>"$tmp/routes"
python3 -c '
import json, sys
end = {n: 140.0 if t == "None" else 20 + float(t)
       for n,t in (line.split() for line in open(sys.argv[1]))}
for line in sys.stdin:
    if not line.startswith("{"): continue
    r = json.loads(line)
    if "selected" in r and 20 <= round(r["sim"],9) <= round(end[r["case"]],9):
        print(line, end="")
' "$tmp/cut" <"$tmp/routes" >"$tmp/prefix"
bash net01/ros-python.sh -m tools.exp08.explore_screen \
  <"$tmp/prefix" >"$tmp/screen.json"
```

`screen.json` 中按 `case` 和 `g` 配对，`checks` 每拍有 C1、C2 各一条。分别查看 `solver_status` 是否非空、`parking` 中等待车身份、`proposed_order` 是否非空及 `decision` 的拒绝原因。要复核上表进出方向与资源矩形，可继续运行以下命令读取同一份路线。

```bash
bash net01/ros-python.sh -c '
import json, sys
from itertools import combinations
from tools.exp08.geometry import conflict, crossing_sides
for r in map(json.loads, sys.stdin):
    routes = {**r["active"], **r["selected"]}
    for a,b in combinations(routes,2):
        if a in r["active"] and b in r["active"]: continue
        hit = conflict(routes[a], routes[b])
        if not hit: continue
        box = hit["bounds"]
        faces = {x:crossing_sides(box, routes[x]) for x in (a,b)} if box else {}
        print(r["case"], round(r["sim"],6), hit["reason"], faces, box)
' <"$tmp/prefix"
```
