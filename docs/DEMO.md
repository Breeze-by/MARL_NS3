# 本机三机器人演示

以下命令在已有的本机 V4 工作区运行。`tools/demo.sh` 使用固定 PPO v1.1.0，可选走廊 Corr6201 或房间 Rooms6101。脚本读取原四路批次留存的 READY 模板、preflight 与停止核对程序，生成本轮独立配置、会话、套接字和日志。运行前需要当前源码与模板的绑定通过、本机 ROS/Gazebo/ns-3 依赖就绪、`/dev/shm` 至少 10 GiB 可用和系统至少 24 GiB `MemAvailable`。同时仅运行一个本机演示。[本机依赖](LOCAL_ENVIRONMENT.md) · [工作区快照中的入口源码](https://github.com/Breeze-by/MARL_NS3/blob/3c3f46bf108ffbccce78deb4b332f48f66a241b3/tools/demo.sh)

## 检查和启动

进入 `MARL_NS3` 目录，在 Bash 中执行以下命令。带图形选项时，从本机图形桌面终端运行。

```bash
# 检查走廊 ROS 直连的配置和启动条件
tools/demo.sh --mode a0 --map corr --check

# 走廊 ROS 直连，同时打开 Gazebo 与中央融合图
tools/demo.sh --mode a0 --map corr --gazebo --merge-map

# 房间 ns-3 Wi-Fi，仅打开机器人侧收到的融合图
tools/demo.sh --mode b --map rooms --merge-map --map-side robot
```

| 参数 | 选择 |
| --- | --- |
| `--mode` | `a0` 为 ROS 直连（默认），`d0` 为 0 ms 本地网关，`d500` 为同一网关单向增加 500 实际毫秒，`b` 为 ns-3 Wi-Fi。 |
| `--map` | `corr` 为走廊（默认），`rooms` 为房间。 |
| `--gazebo`、`--merge-map` | 分别打开 Gazebo 3D 与 RViz，默认均关闭。 |
| `--map-side` | `central` 为中央融合图（默认），`robot` 为机器人侧实收图。 |
| `--check`、`--help` | 前者检查本机配置、绑定和条件后退出，后者显示参数。 |

自主阶段预算为 120 仿真秒，按约 0.25 倍实时节拍运行时需要约 8 分钟，另有初始化和收尾时间。首个探索决策位于 Gazebo 时钟约 G25。V4 先用各自的 SLAM 图，三台机器人都成功完成首个导航目标后才启动融合导航图分发。演示记录归本机 `local-runs/dmo-…/`。[正式四路实验记录](../results/ns3-v4-four-transport/README.md)

## 查看已经运行的演示

在同一项目目录的另一个图形终端加载观察命令。

```bash
source tools/demo.sh
marl_gazebo
marl_rviz 92
```

A0 的融合图在域 `92`。D0、D500 和 B 的中央融合图在域 `91`，机器人实收融合图在域 `92`。用 `marl_rviz 92 /tb1/map map` 可查看一台机器人的本地 SLAM 图，用 `marl_rviz 92 /tb1/shared_navigation/map map` 查看该机使用的导航图。关闭观察窗口后，仿真按原预算及停止条件继续运行。

## 结束和查看记录

可让本轮按预算结束，或在启动终端按 Ctrl+C 请求正常停稳。另一个终端可用本轮真实目录请求停止。

```bash
tools/demo.sh --stop local-runs/dmo-XXXXXXXX
```

运行结束后先看 `host.log`、`run.native.log` 和 `run/launch.log`。结果和退出信息在 `run/result.json` 与 `run.host-exit.json`。网络记录与复制结果在 `network/`，停止核对见 `stop-proof.json`。停止和复制核对通过后才释放本轮原生 RAM 记录。异常退出时保留现场日志和临时证据以供诊断。

## 回放已保存的融合图

在两个图形终端分别加载 `source tools/demo.sh`。一个终端执行 `marl_rviz 93`，另一终端执行以下回放命令。

```bash
marl_view 93 ros2 bag play /mnt/local-runs/q418/q06/bag --loop --topics /clock /merge_map
```

域 `93` 用于单独回放。`q06`、`q02`、`q04`、`q08` 对应走廊 A0、D0、D500、B。回放只发布存档里的地图和时钟，退出时按 Ctrl+C。[四路结果与原始路径](../results/ns3-v4-four-transport/README.md)
