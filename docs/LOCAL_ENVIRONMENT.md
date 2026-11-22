# 本机运行环境与目录

本机联合仿真依赖以下实际运行使用的目录。Git 管理代码、模型、CPU 重放输入以及精选证据和图表。完整 ROS 根文件系统、原生构建产物和原始记录另存于本机。

## 当前机器的依赖位置

工作区根为 `/home/zhuyulab/ns3-workspace`。当前 Git 工程实际路径为 `net-01d/workspace`，同级 `MARL_NS3` 指向该目录。

|组件|本机位置与用途|
|---|---|
|ROS / Gazebo 根环境|`base-01-econ/isolation/rootfs`，提供 Humble 与 Gazebo Classic。|
|机器人基础安装|`base-01-econ/workspace/install` 和同级 `build`。安装内含指向构建库的链接。|
|固定机器人与探索源码|当前工程`workspace/`、根`policy/`、`config/`及`assets/`|
|当前 ns-3 原生库|`net-01d/ns3-lto-portable-followup02/build/lib`，包含实际使用的 13 个 ns-3 共享库。|
|四路 V4 的网络程序与配置头|当前工程 `local-runs/comparison40-20261113/native-build/net01-payload-tcp` 和工作区 `net-01/build/network-full-payload/network_config.h`。原绑定见 [q418 COMMON_BINDING](../local-runs/q418/COMMON_BINDING.json)。|
|既有原生驱动产物|`net-01d/ns3-lto-portable-followup02/driver-out`，用于保留已绑定的既有运行版本。|
|步进观测插件|当前工程 `net01e/followup03/build/step-timing/libnet01_time_control.so`。|
|原步进插件依赖|`net-01/build/time-control-followup04-lifetime/libnet01_time_control.so`|
|时钟观测程序|`net-01/workspace/build/clock-witness-followup04/net01-clock-witness`|
|ns-3.40 原源码及 ns3-gym|`ns-allinone-3.40/ns-3.40`。|
|四路对照的原始记录和演示依赖|当前工程 `local-runs/q418/`。演示从 `ready/` 读取模板，加载 `post_case.py` 等检查程序。四路的开发检查还读取 `local-runs/direct-nav-shared-seed-route-corrected-20261118/ready/u2.json`。|
|新地图诊断原始记录|当前工程 `local-runs/navmaps19/` 至 `local-runs/navmaps22/`。|
|完整旧记录与原始数据|`/home/zhuyulab/ns3-workspace-archive/2026-11-13/research-data`，可通过已保留的路径别名读取。|
|Git 对象公共库|`net-01/workspace/.git`，为当前工程 worktree 提供 Git 对象和引用。|
|BASE、RL、GZ 的 Git 公共库|`base-01-econ/upstream/.git`，为相关源码 worktree 提供 Git 对象和引用。|

## 运行和归档路径

生产入口 `net01e/followup01/production_host.py` 经控制器适配进入 `net01/host_run.py`，再启动网络与场景组件。部分运行目标和构建库仍使用旧阶段编号或绑定绝对路径。重建时要沿着真实入口核对这些依赖。

新回合在 `local-runs/` 中使用独立工单和日志目录、明确配置及预算。历史 READY 保存原运行的配置及证据。[结果索引](../results/README.md)集中提供摘要、图表和原始记录位置。[归档说明](../archive/README.md)登记可恢复的旧资料。

## 可复现范围

- [CPU 记录重放](SETUP.md#cpu-记录重放)使用 Git 中的代码、模型及三份观察输入。
- [本机演示](DEMO.md)使用这里列出的构建产物、模板与运行依赖。
- [新机器重建](SETUP.md#新机器重建)需要重新配置与绑定 ROS、Gazebo、ns-3 和原生依赖。当前运行证据来自已有的本机环境。
