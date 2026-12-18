# EXP-08 固定通行先导的运行与复核

> **执行补记 · 2026 年 12 月 18 日 16:26（北京时间）**　用户决定跳过固定 S02 窄道补测，继续[自主探索](#自主探索入口)。[范围登记](../../results/exploration-exp08/s02-scope.json)只解除 `tb8fix18` 中 `n1b`、`n1a`、`n1n` 三项固定研究验收的前置要求。三个 `REVIEW_REQUIRED` 原判、C1 监测缺口及原始动作证据继续保留。S01、S07 及全部工程闭合与安全要求不变。探索先导仍需分别证明 C1、C2 的真实交接，不能凭此补记启动正式批。
>
> 下文第 1–4 节保留固定专项当时的记录和复现说明。本次不再运行固定窄道试验。实际阶段和进度以[结果页](../../results/exploration-exp08/README.md)及相应执行台账为准。

[研究计划与门槛](../../docs/EXP08_COORDINATION_STUDY.md) · [结果与失败解释](../../results/exploration-exp08/README.md) · [实跑顺序](../../local-runs/tb8fix18/plan.json) · [逐轮记录](../../local-runs/tb8fix18/progress.jsonl) · [独立复查](../../local-runs/tb8fix18/fixed-reviews.jsonl)

**2026 年 12 月 18 日，原批 `tb8fix18` 的 8 个位置均已使用。** 八轮均按 G20–140 完整执行，原工程退出合格，无启动补测。S01 三轮和 S07 两轮通过本项验收，S02 三轮保留 `REVIEW_REQUIRED`。该批不能证明未知地图预约有效，也未取得正式探索批次的放行资格。保留原始工单和失败状态，禁止再次使用原目录、物理身份及会话号执行。

## 1. 读原始记录

| 顺序 | 场景、物理种子、原生种子 | 原实跑身份及会话号 | 本项判据 |
| --- | --- | --- | --- |
| 1–3 | S01 十字，347520908，818420037 | [i1n NR](../../local-runs/tb8fix18/audit/i1n.json)、[i1a C1](../../local-runs/tb8fix18/audit/i1a.json)、[i1b C2](../../local-runs/tb8fix18/audit/i1b.json)，2026130101–103 | G55 双请求。预约臂须无共占且两车完成有授权的进出和交还。 |
| 4–6 | S02 侧袋，131258520，1961763301 | [n1b C2](../../local-runs/tb8fix18/audit/n1b.json)、[n1a C1](../../local-runs/tb8fix18/audit/n1a.json)、[n1n NR](../../local-runs/tb8fix18/audit/n1n.json)，2026130104–106 | 九个原任务与三段通行分开核查，追加清空不抵扣原任务失败。 |
| 7–8 | S07 受控故障，1029856643，818420037 | [d1a C1](../../local-runs/tb8fix18/audit/d1a.json)、[d1b C2](../../local-runs/tb8fix18/audit/d1b.json)，2026130107–108 | G55/G65 申请。验证速度抑制、指定取消、同一持有车清空及下一车真实通过。 |

在工作区根目录执行下列只读命令。已有独立审计落盘，无需再运行审计或仿真。

```bash
cd -P MARL_NS3
python3 -B -m tools.exp08.fixed preview
cat local-runs/tb8fix18/progress.jsonl
cat local-runs/tb8fix18/fixed-reviews.jsonl
```

- `execution.jsonl`、`post-exit/<身份>/proof.json` 记录进程退出、时钟、停稳、动作归属与复制。原 `QUALIFIED_WINDOW` 只说明工程窗口有效。
- [独立审计](fixed_audit.py)按照离散计划核对真实授权，以独立 Gazebo 车身足迹检查入口、出口、共占和无权入区。看 `audit/<身份>.json` 内的 `gate_pass`、`gate_failures`、`goals`、`visits`、`handoffs`、`recoveries`、`holds` 和 `faults`。ROS 与原生接触流各自标注资格，原生缺测不能据为无接触。
- `passage_complete` 要求所有原目标成功且各段按方向完成。S07 强制取消一项，原成功数为 4/5，两次都额外完成 1/1 清空，故故障恢复的 `gate_pass` 为真，原目标全成功的 `passage_complete` 为假。固定工单完整记录至 G140，不用自主探索的覆盖率提前终止。
- S02 首次失败后停止了后续派发。[专用审查驱动](fixed_review.py)逐次比对原停机证据与未通过原因，单列三条 `DIAGNOSTIC_REVIEW`，再按原顺序采集仍未启动的固定诊断。没有修改原审核、重试失败动作、补齐缺失样本或恢复探索资格。此驱动仅适用于这一批已留存的身份和证据，不可移作未来试验绕过门槛的入口。

## 2. 原执行口径

[固定工单构造](fixed_orders.py)复用原场景、出生姿态、释放时刻及端点允许区。NR 按固定任务派发，不计入自主探索 C0 的成绩。C1 用固定优先级 Cooperative A*，C2 用 CBS。两者都将离散解转换为资源访问顺序，真实车身状态决定何时放行。S07 给后车加两个尚未释放的私有等待顶点，使 G65 的申请不可能抢在 G55 之前。

[固定执行器](fixed_hq.py)保留原 Nav2 动作和 A0 监督链，与探索入口共用[授权、原动作闭合、同租约接续及连续三份清空判定](execution.py)。固定场景明确给出保护区和进出方向，额外动作也须得到新 UUID。选点依据实际收到的图和位姿，真值只供独立评价和原有保护。

| 原工单 | 有条件追加的动作 |
| --- | --- |
| S02 第 6 项 | 原东端目标为 (2.32, 0.08) m。原任务结束后若持有车仍独占并停妥，G85–105 允许在原租约内尝试一次东向清空。第 10 项目标为 (2.42, 0) m，允许区 [2.36, 2.48] × [−0.05, 0.05] m，落在原东端允许区内。原目标成功但仍占道也须走该核验。 |
| S07 第 4 项 | 沿用 [EXP-03 原始干预](../exp03/README.md)，G59.50–69.00 只抑制已确认的 tb1 目标，G70–71 对原执行句柄发起一次取消，G85–105 在终态确认、唯一占区和停妥后允许同车清空。第 6 项沿用 (1.12, 0.06) m。 |

`workorders/<身份>.json` 内的 `exp08_clearance` 单独登记可选动作。审计中 `audit/<身份>.analysis-order.json` 仅将同一登记展开给原动作读取器，无论追加是否触发都保留它的状态。

## 3. 新增离线检查

原批前共通过 9 项新增检查。下表命令从 `MARL_NS3` 的物理项目目录执行，不启动仿真。需要本机[原有环境和历史证据](../../docs/LOCAL_ENVIRONMENT.md)。

| 命令 | 本次结果 | 范围 |
| --- | --- | --- |
| `OPENBLAS_NUM_THREADS=1 python3 -B -m unittest -v tools.exp08.test_fixed` | 6/6，先完成 5 项，补测 1 项无授权入区边界 | 八槽静态准备、离散解与独立穷举、唯一占用及 ACK、旧 n1a/n1b 清空证据、追加区域、交还边界。静态准备只用临时目录，不放行。 |
| `bash net01/ros-python.sh -m unittest -v tools.exp08.test_fixed_runtime` | 3/3 | 用既有 ROS Python 环境和离线收件替身驱动原分配器、注册与真实句柄判定逻辑。覆盖成功仍占道、错向、失去回执、过期数据、未停稳、退路受阻和受控取消后的安全接续。 |

## 4. 将来单独获准复现时

新任务用**全新的短目录和未占用会话段**，因为工单、执行文件、套接字和归档均对应唯一的物理尝试。先看[共享主机与资源要求](../../docs/EXP08_COORDINATION_STUDY.md#7-资源时长和后续范围)。确认用户授权、主机资格、原导航绑定与两路接触监听器可用后再执行。命令使用 Bash，`EXP08_TASK` 是以 `tb` 开头的 3–12 位小写字母、数字和短横线组成的任务名，`EXP08_SESSION_BASE` 是已登记且未使用的正整数基数，预留基数加 1–8 及 101–108 的会话号。

```bash
args=(--task "${EXP08_TASK:?请填新任务名}" --session-base "${EXP08_SESSION_BASE:?请填新会话基数}")
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m tools.exp08.fixed "${args[@]}" preview
python3 -B -m tools.exp08.fixed "${args[@]}" plan
python3 -B -m tools.exp08.fixed "${args[@]}" seal
```

核对封存状态、种子、原生观察器和各执行入口后，以下命令**实际启动下一轮**。每轮独立审核，失败即停。只有明确未进入自主阶段、全部进程已退出并取得补测授权时，才可沿用原复核规则登记一个新身份。自主后的失败保留，禁止替换。

```bash
python3 -B -m tools.exp08.fixed "${args[@]}" run --limit 1
```

## 自主探索入口

使用 [EXP-08 批处理](batch.py) 和[预登记顺序](plan.py)。三车沿用原 Waffle、F1、ROS 直连和 5 仿真秒分配节拍。A、B、C 依次为 A1 下的 C0、C1、C2，D、E、F 依次为 A2 下的 C0、C1、C2。C0 用原探索入口，C1 和 C2 根据实收路线与占用安排通行。仅记录中央 T95 和 T98，前者只计时，后者请求停机，正常自主上限为 G20–140。保护和停机检查优先。

| 预登记任务 | 实验安排 | 首发会话号 |
| --- | --- | --- |
| `tb8pil18`，探索先导 | 双环办公室 d1，种子 88698309，顺序 ABFCED。环廊房间 r1，种子 213428873，顺序 DECFBA。共 12 轮。 | 2026131101–2026131112 |
| `tb8main18`，候选正式批 | d、r、o、h 各 3 个新种子，每个区组 6 臂，共 72 个计划位置。[逐区组种子和顺序](../../docs/EXP08_COORDINATION_STUDY.md#5-正式配对与发布顺序) | 2026133101–2026133172 |

同一区组共享物理种子，四图均用原生种子 2026124100、运行号 1。不同目录里的 `d1`、`r1` 不共享物理种子。先导、压力先导与正式批的会话段和分析分母严格分开。上表只列预登记位置，不能据此推断已放行或已完成。

### 查看与运行

从工作区根目录在 Bash 中查看预案。下列命令只打印顺序，不建单、不启动仿真。

```bash
cd -P MARL_NS3
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m tools.exp08.batch --task tb8pil18 preview
python3 -B -m tools.exp08.batch --task tb8main18 preview --pilot tb8pil18
```

先查 `local-runs/<任务>/`。若已有目录，先读 `plan.json`、`execution.jsonl`、`progress.jsonl` 与最后一个实际身份的 `audit/<身份>.json`。目录已创建时禁止重做 `plan`、重用会话或删除日志。若计划未封存完整，先排查原因。每次新启动前确认[用户授权、主机资源和安全要求](../../docs/EXP08_COORDINATION_STUDY.md#7-资源时长和后续范围)。

只有未建单的首次先导才执行下面的建单命令，`plan` 同时封存工单。恢复时只对已核实、仍有未执行位置的同一批次运行 `run`。首轮单独检查，之后串行，每次最多发放一个位置。

```bash
task=tb8pil18
if [[ ! -e "local-runs/$task" && ! -L "local-runs/$task" ]]; then
    python3 -B -m tools.exp08.batch --task "$task" plan
fi
```

以下命令可能实际启动一轮，执行前核对当前 `task`。若已有物理启动记录，先确认退出和审计状态，禁止并行重复启动或绕过首个未完成位置。

```bash
python3 -B -m tools.exp08.batch --task "${task:?先核对批次名}" run --limit 1
```

### 监测缺口与恢复

- **停机与审计。** 核对原宿主、观察器、所有权回收、记录复制及 [EXP-08 独立审核](audit.py)。T98 提前结束可留下 `STOPPED_WITH_CLOSURE`，以 `observed_window_qualified`、在线与离线首达一致及安全证据共同确认。接触阳性、无权入区、错误交还、未关闭动作或证据不符立即停批。不得为等待交还拖长 T98 窗口。
- **监测缺口。** `review_gap` 为真时查原生与 ROS 监测、进程退出和缺失区间。经审查可继续时，才对已暂停身份使用 `review-gap <实际身份> --reason "<证据和原因>"`，写入 `monitor-reviews.jsonl`。确认缺口只允许继续处理，不能补记无接触或作为双源合格的交接证据。
- **启动失败。** 只在已核实自主尚未开始、进程清退且补测获准后使用 `retry <原身份> --reason "<证据和原因>"`。同一条件限一次后继，身份追加 `r`，会话号加 100。封存后再显式 `run`。自主后失败、缺测及未达保留原判。只有正式批可按授权登记 `review-skip`，不得用跳过的位置让先导合格。

### 从先导到正式配对

先导 12 个原位置均须有合格记录。[交接审计](passage_audit.py)需要双方在真实竞争下改变放行、后车在区外等待、前车实际清空交还、后车获准实穿并交还。C1 和 C2 各至少核实一次 `passage.strict_handoffs`，另有无竞争正常派发 `passage.clear_dispatches`。用于这些结论的记录须双源合格、运行版本与封存绑定吻合。仅求解成功或出现等待不够。

缺少真实竞争时，先独立登记压力场景、顺序和种子。仅在已授权范围内用新的 `tb8` 前缀短任务名及未用会话段，以 `plan --stage pressure --first-session <首会话> --block <区组> <臂序> <新种子>` 建立单独任务。不同区组可重复给出 `--block`。压力先导不能填补缺失的 12 轮或加入正式样本。若改变执行器版本，须用相同新版本重新取得独立准入证据。

只有先导验收通过、正式批获准且目录尚未创建时，才使用 `python3 -B -m tools.exp08.batch --task tb8main18 plan --pilot tb8pil18`。若还需引用已完成的压力先导，建单时逐项附加 `--supplement <压力任务名>`。先核对 `pilot-gate.json` 与正式计划，再按上面的单轮方式运行。全部写入者退出后，用[汇总工具](report.py)对每批单独生成表图，输出放进新目录。
