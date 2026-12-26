# 环境与运行说明

新单 AP 通信仿真使用 [Light v1.0.0](releases/stage-v3-light-v1.0.0.md)，固定 F1 + A2 + C0，每 5 仿真秒分配一次。从项目物理根目录用 [`tools.tb_light`](../tools/tb_light/README.md) 建单，必须明确给出 `--arm good` 或 `--arm load:240`。新工单默认 `light`，仅做对照时显式选择 `--profile compact`。执行与归档读取建单时封存的配置。[实测结果](../results/tb-light/README.md)

此设置只适用于单 AP 仿真。双 AP 和实车配置不变。复现[安全修订 v2.3.0](releases/stage-v3-safe-v2.3.0.md) 时，[D0 本地网关入口](../tools/tb_t98/README.md)默认每 5 仿真秒分配一次，建单时可用 `--period-s 2` 选择 2 仿真秒。本机环境和新机器重建要求见下文。

历史 ns-3 集成 v2.0.0 发布固定 ROS 直连 V4。后续本机 V4 在 A0、D0、D500、B 四种传输方式中都完成过合格的闭环运行，其中 B 的跨端关键业务实际通过 ns-3 Wi-Fi。[当前状态](CURRENT_STATUS.md) · [四路运行结果](../results/ns3-v4-four-transport/README.md)

## CPU 记录重放

记录重放已使用 Python 3.10、NumPy 1.21.5、SciPy 1.8.0 和 PyTorch 2.12.0 CPU。依赖清单见 [requirements-cpu.txt](../requirements-cpu.txt)。只加载本项目的可信 checkpoint。

```bash
python3 tools/replay_cpu.py --output outputs/current-cpu-replay.json
```

重放核对包内三份真实观察的编码、条件 mask、logits 和动作。每次执行使用新的输出文件名。

## 当前机器上的联合系统

当前环境沿用Ubuntu22.04、ROS 2 Humble、Gazebo Classic11.10.2和已有ns-3.40。打包SLAM、nav2_bringup与已安装Nav2子包的版本不是一个统一版本号，具体原始来源见`provenance/historical-dependency-inventory.json`及各包package.xml。

[本机环境清单](LOCAL_ENVIRONMENT.md)列明 rootfs、机器人 build/install、原生网络程序与库、插件、时钟观测和原始记录位置。可用的运行入口、可视化及停止方式见[本机三机器人演示](DEMO.md)。

## 新机器重建

在新机器上需要准备原版本的 ROS 根文件系统和构建环境。以下命令是重建机器人工作区的基本步骤。

```bash
source /opt/ros/humble/setup.bash
cd workspace
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select \
  base01_diff_drive nav2_bringup slam_toolbox multi_robot merge_map multi_robot_exploration rviz2-panel
source install/setup.bash
```

重建前取得记录版本的 ROS、Gazebo、TurtleBot3 和 Nav2 依赖，固定原驱动、SLAM 和导航行为。原 bwrap 调用使用本机目录绑定及容器内的 `/project`、`/mnt`，迁移时按清单重配。

原生网络程序及其库还需按当前源码与原构建版本重建和绑定。生产链为 `net01e/followup01/production_host.py` 经控制器适配进入 `net01/host_run.py`、网络和场景入口。新实验生成独立的 READY 工单。

## 模型和研究约束

历史 PPO 对照模型是继承已训练权重后追加训练的 RL04 checkpoint-00512，父运行完成 2048 次联合决策。Git 提供父运行记录、模型选择和进程退出证据。

v3 通信比较固定 F1 + A2 + C0、目标生命周期、SLAM 和 Nav2。旧版 PPO 对照保留模型、编码和掩码。关键业务必须真实过网，安全与未知状态如实处理，不能将静态重放当作物理运行。新配置和实验应独立登记，而不是直接使用旧回合输出或重新训练模型。
