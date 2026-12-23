# Waffle 通信实验的进程退出修订

后续已单独授权的同类 Waffle 通信工单优先使用此入口。沿用 [tb_comm 的通信条件、仿真时钟和验收规则](../tb_comm/README.md)。只在新工单的启动环境挂载两份修订库，并调整 R92 观察器的退出顺序。显式复现历史实验时沿用原入口和原协议。

## 2026 年 12 月 21 日定向验收

[五轮计划](../../local-runs/tbfix21/plan.json)按[执行记录](../../local-runs/tbfix21/execution.jsonl)串行完成。**5 轮均通过工程和通信审计，56 个目标请求全部接纳并闭合。** 每轮均确认停稳、两份修订库实际装载、观察器引用释放及原生进程正常退出。ROS 与 Gazebo 原生接触监测均合格，未观察到非地面接触。原研究的五次失败保留原判，本次验收不计入其样本。

| 原编号 | 工况（单程仿真秒） | 新目录 | 接纳 / 请求 | 进程退出 | 双源监测 |
| ---: | --- | --- | ---: | --- | --- |
| 3 | 宽门房间 w1，固定 0.30 | [tbf21r03](../../local-runs/tbf21r03/) | 13 / 13 | 正常 | 合格 |
| 14 | 宽门房间 w2，固定 0.40 | [tbf21r14](../../local-runs/tbf21r14/) | 11 / 11 | 正常 | 合格 |
| 26 | 宽门房间 w1，抖动 0.30 ± 0.10 | [tbf21r26](../../local-runs/tbf21r26/) | 12 / 12 | 正常 | 合格 |
| 30 | 宽门房间 w2，抖动 0.30 ± 0.20 | [tbf21r30](../../local-runs/tbf21r30/) | 11 / 11 | 正常 | 合格 |
| 35 | 交叉走廊 x1，固定 0.30，地图和路线丢弃概率 10% | [tbf21r35](../../local-runs/tbf21r35/) | 9 / 9 | 正常 | 合格 |

- **原第 14 轮**的内核记录把规划器崩溃定位到 Fast DDS 2.6.12 订阅匹配时的空指针访问。本次同工况运行未经历原先的清图后重新订阅过程。[隔离测试](test_resubscribe.py)单独销毁并重建订阅，[记录](../../local-runs/tbfix21/dds/resubscribe.log)显示两次均匹配一个发布者，各收到 3 帧序号递增的地图。该测试未复现原异常时序。
- **原第 30、35 轮**在 Gazebo 退出时发生工作线程等待自身结束。
- **原第 3、26 轮**分别在 Gazebo 和 R92 运行器退出时报告内存分配错误，缺少原始调用栈，无法确认两者同因或已彻底消除。

## 修订与核验

| 组件 | 候选修订 | 工单证据 |
| --- | --- | --- |
| [Fast DDS](dds_reader.patch) | 同步处理读者匹配通知与监听器停用 | [装载核验](native.py)逐一比对三台车的规划器、R92 观察器及 Gazebo 进程实际映射的设备号和 inode |
| [Gazebo transport](gazebo_transport.patch) | 由进程持有 I/O 管理器，避免最后一个连接在工作线程上清理管理器并等待自身退出 | 比对 `gzserver.maps` 中实际执行的传输库与工单绑定文件 |
| [R92 观察器](observer.py) | 在保存原始记录后关闭单线程执行器，释放取样回调和节点，关闭 ROS 上下文并核查引用 | `observer-close.jsonl` 记录各阶段的进程号、会话号和线程号。结合运行器退出码及实际进程归属复核 |

## 使用

在项目根目录执行。两份构建产物位于 `local-runs/tbfix21/` 下的 `dds/` 和 `gazebo/`。首次准备空目录时使用 [DDS 构建脚本](dds_build.sh) 和 [Gazebo 构建脚本](gazebo_build.sh)。保留已绑定版本，后续试验复用相同文件。

下列检查均在隔离环境执行。第一项核验 DDS 身份和网关，第二项验证 Gazebo 空世界正常停机，第三项检查订阅重建和真实 ROS 观察器回收。均不启动机器人。

```bash
bash tools/tb_stable/dds_test.sh
bash tools/tb_stable/gazebo_test.sh
/usr/bin/python3 -B -m unittest tools.tb_stable.test_resubscribe tools.tb_stable.test_observer
```

以下命令仅用于已授权的新工单。按登记计划设置任务名、通信条件、案例、物理种子与独立会话号。每个任务只含一个案例。

```bash
/usr/bin/python3 -B -m tools.tb_stable --task "$TASK" --arm "$ARM" \
  plan --case "$CASE" "$SEED" "$SESSION" --reuse-build tbd2001
/usr/bin/python3 -B -m tools.tb_stable --task "$TASK" --arm "$ARM" run
```

[入口](__main__.py) 将 `tb_stable` 写入计划和工单，同时绑定两份库、构建脚本、补丁及退出与装载检查代码。原有工单继续使用原入口。运行或审计失败时保留原始数据，停止并复核。

在 `local-runs/$TASK/` 下核对 `progress.jsonl`、`audit/$CASE.json` 和 `comm-audit/$CASE.json`。最后一份文件须显示 `VERIFIED`，其中 `evidence.stability` 包含观察器关闭记录及实际库映射。仅在所有检查通过并符合原有存储条件时自动归档。
