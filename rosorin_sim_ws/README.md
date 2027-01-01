# ROSORIN 麦轮机器人探索与部署准备

本目录是 [MARL_NS3](../README.md) 的 ROSORIN 工作区。当前[仿真定版 v1.0.0](releases/rosorin-sim-v1.0.0/README.md) 采用 `deploy06/release`。中央端用 F1 + A2 分配探索目标，各车用 06c SLAM 建图、Nav2 导航。里程计按车轮关节实际转速积分，融合 IMU 与 EKF，目标位置容差为 0.10 m。

## 从哪里开始

- **第一次接触实车**　先读[实车部署手册](deployment/README.md)第 0、1 步。保持电机不能驱动，在车载 ROS 2 终端运行 [first_check.py](deployment/first_check.py) 做只读盘点。实车四轮反馈接口仍待确认，参见[厂家源码与固件核查](deployment/四轮反馈核查.md)。
- **查看仿真结果**　[联合验收报告](study/deploy06/README.md)汇总各批成绩与故障，[版本清单](releases/rosorin-sim-v1.0.0/manifest.json)记录定版参数、工单和种子。ROSORIN 与主项目 Waffle 实验分别计分。
- **复现实验**　先核对下方本地依赖，再按[仿真方法与复现步骤](study/deploy06/protocol.md)构建插件并检查环境。不要将仿真启动器或 x86_64 插件直接部署到车上。

## 定版成绩

| 实验 | 结果 |
|---|---|
| [三车闭环](study/deploy06/release.md) | 三张地图、每图三组种子，另有六轮扰动。15/15 工程合格且达到 98% 正确覆盖，11/15 自主结束，10/15 严格通过。每轮最多 120 仿真秒。 |
| [单车耐久](study/deploy06/endurance/README.md) | 一次连续 30 分钟，完成 17 圈，106 个成功目标全部在 10 cm 内停稳。最后一个目标在预算到期时取消。 |

单车耐久没有验证三车长时间无线协同。以上成绩均来自仿真，实车尚未验收。

## 本地环境与入口

从主仓库根目录进入工作区。查看帮助不会启动仿真。

```bash
cd rosorin_sim_ws
./sim.sh joint --help
```

Git 保存源码、配置、部署工具和验收摘要。全新克隆仍需以下本地资料。

1. 从厂家的 `ROS_Robot/3 源码资料/ROS2/src.zip` 导入车型描述。原厂教程、源码包、固件和派生网格留在本地。
2. 仿真主机需要 ROS 2 Humble 隔离根文件系统、BASE 构建与安装目录、Gazebo 插件、ns-3.40 原生依赖和场景。路径见[版本清单](releases/rosorin-sim-v1.0.0/manifest.json)和[主项目环境说明](../docs/LOCAL_ENVIRONMENT.md)。
3. 还需在本地提供与 Humble 匹配的 `nav/localization/{lib,share}`（互补滤波和 robot_localization），以及主仓库 `local-runs/rosodrop02` 的无线构建输入和原生库。旧版回放及审计脚本需要对应的本地工单。例如 `nav.shared_turn_test` 会读取 release-X3 的实收地图。
4. 原始工单、抓包、构建产物和定版压缩快照保留在原实验主机的工作区。历史报告中标为“本地”的路径相对于原报告目录，在实验主机上查阅。

在满足环境条件的主机上，将示例路径替换为实际文件路径后执行初始化。

```bash
python3 import_description.py '/原厂/ROS2/src.zip'
./sim.sh build
./sim.sh sil-build
```

完成上述构建及第六轮插件准备后，按共享主机资源要求选择一项运行。

| 命令 | 用途 |
|---|---|
| `./sim.sh joint x1` | 单个三车闭环工单 |
| `./sim.sh joint matrix` | 定版 15 轮矩阵 |
| `./sim.sh joint matrix --shared-turn` | [合图转向净空对照](study/deploy06/shared.md)，与定版分开记录 |
