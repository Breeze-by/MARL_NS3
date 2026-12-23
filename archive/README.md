# 历史归档与备份

日常工程从[项目入口](../README.md)开始。文档在[docs](../docs/README.md)，结果在[results](../results/README.md)。较早的实验按原版本、预算和失败分母阅读。

## 2026 年 12 月 20 日无损归档

本次仅处理 13 个历史批次中已通过原批次成功判定和退出核查的工单。下表按文件实际分配的磁盘块统计，全部 2,525 份文件通过解压比对，入选文件占用减少 91.33%。

| 归档范围与本机记录 | 工单数 | 文件数 | 归档前（GiB） | 归档后（GiB） | 释放（GiB） |
| --- | ---: | ---: | ---: | ---: | ---: |
| [十图对照与探索配置对照](../local-runs/tbcold20/first-progress.jsonl) | 151 | 1,208 | 102.39 | 10.28 | 92.11 |
| [其余 11 个历史批次](../local-runs/tbcold20/extension-progress.jsonl) | 222 | 1,317 | 168.83 | 13.25 | 155.58 |
| **合计** | **373** | **2,525** | **271.22** | **23.53** | **247.69** |

首批为 `tbfinal16` 和 `tbcmp15`。第二批为 `stage-v2-transport`、`stage-v2-transport-five`、`stage-v2-transport-ppo`、`rp22`、`c42`、`cct16`、`rd14b`、`rd14c`、`base26-v2`、`base26-ppo` 和 `ps25`。原始录包、日志、抓包和通信账本按文件归档。最近 45 个工单、失败记录和运行依赖均保持原样。

从项目物理根目录操作。历史仿真数据仍在原目录，冷存文件在原名后加 `.zst`。复查已归档的 ROS 录包、重跑依赖原文件的审计或统计脚本前，按需恢复对应工单。恢复保留压缩件，不覆盖已有文件，需要额外磁盘空间。不要在正在运行的任务目录中恢复。

```bash
cd -P /home/zhuyulab/ns3-workspace/MARL_NS3
# 查看单个压缩件的大小
zstd -l local-runs/tbfinal16/o1f1a1/network-gateway.json.zst
# 恢复单个文件
python3 -B -m tools.run_archive restore local-runs/tbfinal16/o1f1a1/network-gateway.json.zst
# 或完整恢复一个工单，包括录包各分片和对应的旁路记录
python3 -B -m tools.run_archive restore local-runs/tbfinal16/o1f1a1
```

[恢复工具](../tools/run_archive.py)按物理路径查找同级 `<工单>.network/`、其 `native/` 及 `observe/` 的对应记录。也可把 `restore` 的目标换为一次归档的逐文件日志，按其中 `archived` 条目还原。旧批次的整份日志可能涉及上百 GiB，通常只需恢复单个工单。

本次本机筛选与归档记录保存在 [`local-runs/tbcold20/`](../local-runs/tbcold20/)。`first-manifest.jsonl` 和 `extension.jsonl` 是两次筛选清单，实际处理结果以 `first-progress.jsonl` 和 `extension-progress.jsonl` 为准。每个原件放入同目录的临时压缩件，完整解压后与原件逐字节比对。只在比对通过、压缩件落盘、源文件未变并且节约磁盘块时才替换未压缩副本。压缩件是原始证据，仍需保留。原位冷存不提供异盘备份。

新工单按[自动归档入口](../tools/tb_t98/README.md#存储与恢复)建单和运行。归档只在合格工单完成退出审计后执行，未达、缺测、接触异常和失败记录保留原件。原定版入口及原有工单不变。

## 2026 年 12 月 18 日归档调整

按用户要求删除了外层目录 `/home/zhuyulab/ns3-workspace-archive`。11 月 13 日[原归档清单](../provenance/cleanup-20261113/ARCHIVE_MANIFEST.json)中的 **208 处别名已在项目内原路径换回同名实物文件或目录**。三份已过期的 11 月 10 日、12 日状态页及旧本地 bundle 已清除。[当时的清理记录](../provenance/cleanup-20261113/CLEANUP_RESULT.json)保留原文，其中的外部路径已失效。

## 从本机 Git 库复查版本

11 月 22 日完整包的 30 个分支、3 个标签所指对象在 `net-01/workspace/.git` 均可达，包括[工作快照](https://github.com/Breeze-by/MARL_NS3/tree/backup/worktree-20261122) `3c3f46b`。其中 7 个旧分支名已退役，旧 `main` 指向 `68799f670e3`。[RETIRED_BACKUPS.md](../local-runs/pre-net01/RETIRED_BACKUPS.md) 仅作原引用与对象编号索引，其中的旧文件链接已失效。两个独立启动诊断提交 `443b8814`、`d5528e2e` 在 `net-01/gz-startup-followup03` 的 `master` 历史中。

在本机复查，或将快照克隆到全新目录，均无需访问远端。

```bash
ws=/home/zhuyulab/ns3-workspace
git -C "$ws/net-01/workspace" show -s --oneline 3c3f46b
git -C "$ws/net-01/gz-startup-followup03" show -s --oneline 443b8814 d5528e2e
git clone --local --no-hardlinks --single-branch -b backup/worktree-20261122 \
  "$ws/net-01/workspace" "$ws/MARL_NS3-restored"
```

## 早期 BASE、Gazebo 和策略实验

原始记录、失败证据、输入、身份清单和日志已移至 [local-runs/pre-net01/](../local-runs/pre-net01/) 下的同名阶段目录。经检查，15 棵旧工作树没有未提交的源码变动，已用 Git 非强制移除。原分支和提交保留在 `base-01-econ/upstream/.git`，其余 7 棵工作树登记未变。

| 阶段目录 | 分支 | 归档时提交 |
| --- | --- | --- |
| `base-02-central` | `base-02/central-interface` | `3eef0e17` |
| `base-02-tf-fix` | `base-02/tf-readiness-fix` | `672ef4ad` |
| `gz-01-followup-01` 至 `-05` | `gz-01/followup-01` 至 `-05` | 依次为 `c743e934`、`576d18a0`、`f78b0be7`、`96ce530b`、`6f3d6267` |
| `gz-01-followup-06` 至 `-10` | `gz-01/followup-06` 至 `-10` | 依次为 `6b0e19d4`、`49bfa836`、`1a290a2b`、`77cb8476`、`ea377a17` |
| `policy-freeze-01` | `policy/freeze-lifecycle-v1` | `9c370331` |
| `policy-release-01` | `policy/release-01` | `de8e5691` |
| `rl-02-followup` | `rl-02/followup` | `b1b437e6` |

例如，`git -C "$ws/base-01-econ/upstream" show -s --oneline c743e934` 可查第一轮 Gazebo 跟进版本。需要源码时，可用上面的本地克隆命令，将来源改为 `"$ws/base-01-econ/upstream"`，选择表中分支并指定新目录。重现旧脚本时需恢复原阶段的 `workspace/` 相对布局并核对绝对路径。

`gz-01-followup-01` 和 `gz-01-followup-02` 各自的 `evidence/retained-build/workspace/gz01/phase_probe/build/libgz01_phase_probe.so` 保留了当轮实际插件，按原相对路径放回对应版本。`gz-01-followup-06/diagnostic-slam/` 保留了诊断程序和输入输出。

## 查看和恢复冷存数据

11 月旧批次中，`local-runs/`、`net01d/`、`net01e/` 仅部分成功工单的大型抓包和账本等采用原位冷存。选取时避开现役依赖及直接绑定的文件。压缩件先在原目录落盘，解压流与原件用 `cmp` 逐字节比对通过，才由同名 `.zst` 替代未压缩件。复核前先查原名和同名 `.zst`，冷存文件仍是有效记录。

下表按压缩前单文件至少 16 MiB 的选取范围统计。抓包原名为 `wifi-*-0.pcap`，账本为 `packet-ledger.jsonl`。

| 项目内路径 | 入选文件 | 入选数量 |
| --- | --- | --- |
| `local-runs/{rp22,c42,causal-followup-20261113}/*.network/native/` | 抓包和账本 | 190 份 |
| `net01d/followup04/runs/*.network/native/` | 仅抓包 | 8 份 |
| `net01e/{followup03,followup04}/gz-runs/*.network/native/` | 抓包或账本 | 15 份 |
| `local-runs/{rp22,c42,rd14c,cct16,rd14b}/<物理工单>/` | `network-gateway.json` 和 `controller/consumer-trace.jsonl` | 171 个成功窗口，共 342 份 |

`net01d` 和 `net01e` 中另有 27 份直接绑定文件保留原样。旧脚本需要原名时，先恢复所需的各类文件。注意 `<物理工单>/` 和 `<物理工单>.network/` 是同级目录，后者的 `native/` 中另有抓包和账本。

从项目根目录用 Bash 查看单个抓包的压缩信息。先确认文件存在，`zstd -l` 不会生成解压副本。

```bash
dir=local-runs/rp22/c04.network/native
z="$dir/wifi-0-0.pcap.zst"
[[ -f "$z" && ! -L "$z" ]] && zstd -l -- "$z"
```

若旧工具必须读取原文件名，确认磁盘空间后在同一终端选择单文件或该工单目录。下面的命令保留压缩件，跳过已存在的原名和链接。只在解压成功后复算。

```bash
files=("$z")
# 若需该工单三处目录的压缩件，用以下两行替换上一行
# job=local-runs/rp22/c04
# files=("$job"/*.zst "$job"/controller/*.zst "${job}.network"/native/*.zst)
for src in "${files[@]}"; do
    [[ -f "$src" && ! -L "$src" ]] || continue
    target=${src%.zst}
    [[ ! -e "$target" && ! -L "$target" ]] || continue
    zstd -dk -- "$src" </dev/null || break
done
```

## 较早实验与复查入口

| 批次 | 证据入口 |
| --- | --- |
| 同一版本网关和 Wi-Fi 六轮 | [历史报告](../net01e/followup04/REPORT.md) · [通信图表](../docs/communication-comparison-zh/通信方式对比图表汇总.md) |
| 40 个窗口的四种通信方式比较 | [逐条件报告](../local-runs/communication40-v3-20261113/REPORT.md) · [图表](../docs/communication40-comparison-zh/40轮通信方式对比图表汇总.md) |
| 70 个窗口真实时间延时测试 | [逐条件报告](../local-runs/ros-delay-v3-20261114/REPORT.md) · [图表](../docs/ros-delay-comparison-zh/ROS固定延时消融图表汇总.md) |
| P500 仿真时间延时测试 | [本机原报告](../local-runs/communication-causal-test-20261116/REPORT.md) |
| 探索修复单例及此前通信合同 | [B 单例](../local-runs/exploration-repair-20261113/REPORT.md) · [此前六例](../local-runs/causal-followup-20261113/REPORT.md) |

## 远端历史与复算边界

2026 年 11 月 13 日，因旧历史含超过 100 MB 的日志，清理前的 Git 历史曾分成 4 片存入 [backup/pre-cleanup-20261113](https://github.com/Breeze-by/MARL_NS3/tree/backup/pre-cleanup-20261113)。当时已从远端重新克隆、重组并核验，恢复了清理前提交、实跑提交和 v1.1.0 标签，详见[远端恢复记录](../provenance/cleanup-20261113/REMOTE_BACKUP_VERIFIED.json)。本次清理仅复查本机 Git 库。

Git 快照不包含全部大体积实跑数据、ROS 根环境和外部构建产物。复算要核对[本机运行环境](../docs/LOCAL_ENVIRONMENT.md)、原运行绑定、原始输入及工具可见路径。缺少必要证据时不能补推结果，失败记录保留原判定。新任务使用独立的 `local-runs/` 子目录，保留现役 Git 公共库、BASE 安装和构建目录。
