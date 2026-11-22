# 历史归档与备份

日常工程从[项目入口](../README.md)开始。文档在[docs](../docs/README.md)，结果在[results](../results/README.md)。较早的实验按原版本、预算和失败分母阅读。

## 当前 Git 备份

- 本机完整 Git 包为 `/home/zhuyulab/ns3-workspace-archive/2026-11-22/git/MARL_NS3-20261122.bundle`。它包含备份时的 30 个分支、3 个标签和工作快照 `3c3f46b`，已用独立克隆恢复验证。
- [GitHub 工作快照](https://github.com/Breeze-by/MARL_NS3/tree/backup/worktree-20261122)指向同一个提交。备份只覆盖纳入 Git 的内容，实际运行所需的本机环境见[运行环境清单](../docs/LOCAL_ENVIRONMENT.md)。

```bash
git clone --single-branch -b backup/worktree-20261122 \
  /home/zhuyulab/ns3-workspace-archive/2026-11-22/git/MARL_NS3-20261122.bundle \
  MARL_NS3-restored
```

2026-11-22 整理删除了 `net-01/backups/` 和 `net-01d/backups/` 中 46 个重复 bundle，合计 1,147,697,215 字节。7 个旧本地备份分支也已移除，各分支引用及旧 bundle 的提交可从上述完整包恢复。原文件名、引用和恢复提交列在同目录的 `RETIRED_BACKUPS.md`，原回执另存。两个包含独立历史的启动诊断 bundle 保存在该目录的 `unique-startup-diagnostics/`。

## 外层工作区归档

`/home/zhuyulab/ns3-workspace-archive/2026-11-22/` 下保留以下材料。

| 目录 | 内容 |
| --- | --- |
| `legacy-workspaces/` | 两个 BASE-02 阶段、`gz-01-followup-01` 至 `10`、策略冻结与第一版打包、`rl-02-followup`。Git 工作树登记已修复，原分支和数据随目录保留。涉及绝对路径的历史程序如需重放，应先恢复原阶段路径并修复对应 Git 工作树登记。 |
| `workspace-materials/` | 旧 `log/` 中的阶段报告和其他历史交付，以及已由当前指南替代的外层项目说明。 |
| `git/` | 当前完整 Git 备份、旧备份引用索引、回执与独立启动诊断包。 |

仍在使用的 BASE ROS 环境、网络工作树和公用 Git 库，以及仍有历史工具入口直接引用的 `gz-01`、`rl-01` 至 `rl-04` 和发布源仓库 `policy-release-02` 留在工作区原位。旧版状态文档的三个本机别名已从 `docs/` 移除，原件在下面的 2026-11-13 历史归档内。

## 较早实验与复查入口

| 批次 | 证据入口 |
| --- | --- |
| 同一版本网关和 Wi-Fi 六轮 | [历史报告](../net01e/followup04/REPORT.md) · [通信图表](../docs/communication-comparison-zh/通信方式对比图表汇总.md) |
| 40 个窗口的四种通信方式比较 | [逐条件报告](../local-runs/communication40-v3-20261113/REPORT.md) · [图表](../docs/communication40-comparison-zh/40轮通信方式对比图表汇总.md) |
| 70 个窗口真实时间延时测试 | [逐条件报告](../local-runs/ros-delay-v3-20261114/REPORT.md) · [图表](../docs/ros-delay-comparison-zh/ROS固定延时消融图表汇总.md) |
| P500 仿真时间延时测试 | [本机原报告](../local-runs/communication-causal-test-20261116/REPORT.md) |
| 探索修复单例及此前通信合同 | [B 单例](../local-runs/exploration-repair-20261113/REPORT.md) · [此前六例](../local-runs/causal-followup-20261113/REPORT.md) |

## 2026-11-13 的 GitHub 完整历史备份

[backup/pre-cleanup-20261113](https://github.com/Breeze-by/MARL_NS3/tree/backup/pre-cleanup-20261113)保存清理前完整、自包含Git历史的4个分片。备份推送后，已从GitHub重新克隆、重组、核验并实际fetch恢复；原清理前提交、实际运行提交和v1.1.0标签均可找回，见[远端恢复记录](../provenance/cleanup-20261113/REMOTE_BACKUP_VERIFIED.json)。

旧历史曾收进单个超过100MB的日志，因此采用分片bundle保存，避免为了清理重写或丢弃原历史。恢复：

```bash
git clone --single-branch --branch backup/pre-cleanup-20261113 \
  git@github.com:Breeze-by/MARL_NS3.git project-backup
cd project-backup
cat complete-history.bundle.part-* > complete-history.bundle
sha256sum -c SHA256SUMS
git bundle verify complete-history.bundle
git clone --branch backup/local-pre-cleanup-20261113 complete-history.bundle restored
```

日常main从保留的原发布提交建立当前代码快照，不携带这些大日志祖先；旧提交历史仍在备份中。原v1.1.0标签未修改，已有远端研究分支未改写，没有强推。

## 2026-11-13 的本机原始数据归档

目录：`/home/zhuyulab/ns3-workspace-archive/2026-11-13/research-data`。

归档按原工程相对路径保存，逐项位置见[原归档清单](../provenance/cleanup-20261113/ARCHIVE_MANIFEST.json)。旧目录、文档和采集副本已移出，部分原路径仍留有本地访问链接。原始研究数据和失败记录仍在归档中。

Git备份覆盖已追踪内容、额外找到的本地源文件和外层入口文档；此前未追踪/忽略的大型原始数据、ROS根环境和外部构建产物未上传。它们仍保留本地。不能把这个Git备份叫作全部工作目录的云端备份。

链接仅保证本机宿主文件系统的读取，不保证新克隆或bwrap容器自动能看到外部归档。隔离容器若需重读旧原件，应明确只读绑定实际归档路径到原容器位置，或先按清单将该目录恢复到原位置；不从缺失文件猜测结果。当前生产启动链不依赖这些旧回合数据。

## 2026-11-13 的清理记录

- 保留：全部冻结机器人/PPO源码和配置、当前58项绑定、模型伴随记录、实际运行库/插件、ROS环境、Git公共库、最新六例小证据、中文图表与PPO审计。
- 外置：旧诊断/试验输出、原始Gazebo/网络记录、过时阶段计划/报告和旧日期状态文档。失败原件原样保留，不改写为成功。
- 删除：确认可再生成的APT/CMake/test缓存，以及与已追踪PDF逐字节相同的生成目录副本；用户桌面和文档目录的PDF正本保留。
- 原入口文档旧字节还单独保存在本机归档`entry-documents/`；外层README/PROJECT/AGENTS已改为当前工程入口，原通用工程原则保留。

具体范围与大小见[清理结果](../provenance/cleanup-20261113/CLEANUP_RESULT.json)。不要直接删除`net-01/workspace/.git`、`base-01-econ/upstream/.git`或现用build/install；它们仍被当前工程或其他worktree使用。

后续新输出应放到新任务目录，例如`local-runs/`；不要继续往旧输出链接中写入。需要恢复某项历史时只恢复对应目录，不必把整套历史重新放回日常main。
