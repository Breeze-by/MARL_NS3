# 单车长时建图与导航仿真

**06c 的 [long04](long04/summary.json) 在同一次运行中连续完成 30 个仿真分钟。** 17 个完整六点循环，106 次导航成功并在 10 cm 内停稳，最大误差 7.48 cm。第 107 单到达 1,800 秒预算时取消，未计为成功。全程无碰撞、无保护锁停，34,454 个控制周期没有失期。地图坐标变换的观测年龄最高 150 ms，未触及 300 ms 门控时限。

![三次独立运行的地图变换年龄与扫描处理时间，曲线在各次终止时结束](timing.png)

## 06c 单次长窗的三个累计截点

| 指标 | [10 分钟](long04/checkpoint_600.json) | [20 分钟](long04/checkpoint_1200.json) | [30 分钟](long04/checkpoint_1800.json) |
|---|---:|---:|---:|
| 记录到的仿真秒 / 主机耗时秒 | 600.00 / 601.07 | 1,200.03 / 1,202.40 | 1,800.04 / 1,803.39 |
| 实时因子 | 0.9982 | 0.9980 | 0.9981 |
| 行程 / 完整循环 | 73.37 m / 6 | 143.53 m / 11 | 214.49 m / 17 |
| 已发 / 成功 / 在途 / 取消 | 38 / 37 / 1 / 0 | 72 / 71 / 1 / 0 | 107 / 106 / 0 / 1 |
| 10 cm 内停稳 / 最大误差 | 37 / 7.12 cm | 71 / 7.45 cm | 106 / 7.48 cm |
| 轮速积分平面误差 P95 | 73.55 cm | 140.32 cm | 207.69 cm |
| EKF 平面误差 P95 / 航向误差 P95 | 7.32 cm / 1.25° | 9.84 cm / 1.13° | 17.90 cm / 1.55° |
| SLAM 平面误差 P95 / 航向误差 P95 | 4.57 cm / 1.78° | 3.44 cm / 1.61° | 3.00 cm / 1.51° |
| 地图变换年龄峰值 | 70 ms | 100 ms | 150 ms |
| SLAM 驻留内存，起始 53.58 MiB | 77.94 MiB | 89.44 MiB | 124.85 MiB |

![long04 实际轨迹、定位误差、成功后停车误差和进程内存](long04/endurance.png)

- 第 50、104 单（本地 `long04/events.jsonl`）共经历 3 次 Nav2 无进展恢复，分别用 41.71 和 30.99 秒完成。第 50 单一度停在估计距目标 10.9 cm、12.5 cm 处，恢复动作后才到达。没有单目标超时。[17 次返回原点](long04/summary-arrivals.csv)的停稳位置误差范围为 3.75–5.78 cm。
- 最后一单在第 1,789.39 秒发出，1,800.00 秒取消。第 1,800.60 秒确认停车锁存，含停车的累计行程为 214.51 m。运行库和 CPU 记录（本地 `long04/runtime.json`）及导航日志（本地 `long04/nav.log`）确认加载 06c，未报变换过期，13 个导航子进程均正常结束，四个主进程退出码（本地 `long04/exit.json`）均为零。
- 整轮建图日志（本地 `long04/projection.json`）包含启动和停止过程的 1,808 次地图生成，未发现观测时间倒退或积分时间晚于观测时间。锁外整图重绘最长 349.04 ms，扫描等锁最长 18.17 ms，扫描自身工作最长 109.57 ms。地图重绘耗时超过 300 ms 时，新扫描仍能更新坐标变换。
- [最后 5 分钟](long04/timings.csv)相邻扫描连边耗时 P95 已升至 86.65 ms。最终位姿图含 1,718 个节点，记录到一次实际回环校正。内存随建图增长，不能由此判断存在内存泄漏。结果只验证本场景、种子、计算平台的连续 30 分钟，不能推断更长窗口、多车或真机同样稳定。

## 试验边界

沿用 [05 的六点试验](../../deploy05/endurance/run.py)和随机种子 1391281982。Gazebo 以 1 ms 步长、1 倍目标速度运行。实测车轮关节速度积分产生原始里程计，仿真 IMU 经互补滤波后与轮速里程计一起输入 EKF。沿用关闭在线陀螺偏置估计的仿真设置、ODE SOR 0.9 和轮轴驻车。独立观察器记录 Gazebo 车体位姿，只用于离线评分。

- 单车 Nav2 循环执行六个目标，启用去畸变、SLAM 回环、1 秒整图更新、扫描过滤队列 3。任务节点每 100 ms 发本机心跳。本试验没有无线链路、三车协调或未知前沿搜索。第一目标允许发往尚未观测的单元。
- 地图坐标变换、原始扫描、里程计、控制和心跳保持原保护时限，分别为 300、300、150、150 和 500 ms。地图坐标变换一旦过期，车端锁停，本轮结束。Nav2 自身也会拒绝时间差过大的变换，可能先触发动作恢复。记录中的 TF 年龄等于观测时钟减去实际收到的 map→odom 时间戳。原发布程序在扫描时间上加 0.20 秒，故 TF 年龄与扫描首束年龄不同。
- 实读目标检查器与 FollowPath 位置容差均需为 0.10 m。单目标上限 55 秒，超时取消后继续下一站。按[原评分代码](../../deploy05/endurance/analyze.py)，只计动作成功后连续至少 100 ms 的停稳窗口。采样间隔须不超过 60 ms，车体速度不超过 0.015 m/s、角速度不超过 0.10 rad/s、驱动诊断绝对值小于 0.01。另验车体到目标的平面距离不超过 10 cm。到时仍在途的目标取消，不计成功。
- long01 至 long03 使用独立域 87、Gazebo 端口 11587、CPU 14–19 和 34–39。long04 独立使用域 88、端口 11588、CPU 62–73，部分时间与 long03 并行。05 的 [loop06](../../deploy05/endurance/README.md) 使用 CPU 20–31。线程调度、走过的轨迹和主机负载均可能不同，跨轮计时差不能全部归因于一种改动。

## 为什么仅拆出构图仍然不够

[loop06](../../deploy05/endurance/loop06/summary.json) 在 991.96 秒结束。27 段 TF 年龄至少 200 ms 的记录中，25 段的峰值与最近一次整图收件相距不超过 100 ms。原始整图重建与扫描匹配长期共用同一把图锁。发布 TF 的线程虽能定期醒来，仍需处理扫描后才能获得新的观测时间。

**06a** 在图锁内[复制本帧完整几何与距离数据](../slam/snapshot.hpp)，保留捕获时的观测和积分时间。释放图锁后，按原顺序完成所有射线投影及栅格更新，再把[完成的整帧提交给地图服务和订阅者](../slam/update.inc)。地图重绘不再长时间阻塞扫描回调。原 TF 发布函数、图分辨率、扫描筛选和回环阈值均保留。

**06b** 继续处理每一条合格扫描和回环候选链。用哈希集合做成员判断，仍按原顺序遍历。粗匹配遇到规则的跨两格搜索行时，[一次累加同一行的各个候选位置](../slam/fast/row.inc)，保留每束激光的边界判断与原始分母。其余布局走原评分。Ceres 求解和回环决策不变，[对各个不同节点并行更新校正后的投影](../slam/fast/build.py)，全部完成后才继续。

| 独立对照 | 地图与原版逐帧比较 | 结果 |
|---|---:|---|
| check01（本地 `check01/projection.json`） · 06a | 37/37 | 32 秒，地图尺寸、原点、分辨率、占据字节、每格命中数和经过次数均一致 |
| check-b01（本地 `check-b01/projection.json`） · 06b | 143/143 | 135 秒，130 个扫描节点，4 次校正。对走优化路径的每个分数比较原评分，校正投影与串行重算逐点比较，未报差异 |

以上为同一图状态的配对校验，覆盖当次遇到的输入。正常长窗关闭额外的对照计算。早期构建因访问受保护成员失败，保留原日志（本地 `../slam/build-protected.log`）。现由派生类调用原生 CreateFromScans 做比较。

**06c** 针对重复经过同一位置时的相邻扫描匹配。每次匹配要把激光命中点向周围网格扩展，原本在每一格判断是否更新。现在[按行取逐字节最大值](../slam/smear/build.py)，保留内核权重和空白边界。用[同一组射线逐点对照原函数](../slam/smear/compare.cpp)，两种实际核各 4,101 个输入，包含四角、重复和重叠点。8,202 次对照完整网格的每个字节，全部一致。单独计时（本地 `../slam/smear/build.log`）中，12 批 41×41 核操作总耗时 78.34 → 9.42 ms，3×3 核 2.44 → 1.60 ms。这里测的仅是命中点扩展操作，整套导航耗时还包括扫描匹配、图优化、通信和控制。

## 保留的失败与有效时段

**[long01](long01/summary.json) · 06a，共享盘记录。** 233.68 秒、29.31 m、14 次到达均在 10 cm 内停稳，随后因心跳超时取消第 15 个目标。仿真时钟从 237.53 到 238.36 之间记录任务出现 830 ms 空档，主机经过约 840 ms，同期物理步最大间隔约 3.12 ms。控制统计 4,497 周期中 1 次失期。不能仅凭这个空档认定磁盘是唯一原因。后续将任务、ROS 和物理日志放入本轮专属内存文件系统，进程退出后完整归档，仍由原任务线程产生心跳。

**[long02](long02/summary.json) · 06a，独立内存记录。** 前 10 圈完整。第 63、66、67 个目标各达 55 秒取消，第 69 个因地图变换保护取消。第 66 个虽停在目标 4.20 cm 内，航向误差约 91.6°，仍按失败统计。第 64、67 个目标期间共 267 个近障阻挡采样，不能解读为 267 次碰撞。全程无车体接触。22,754 个控制周期有 1 次失期，主机单次工作最长 54.686 ms。四个主进程均正常退出，任务未走满 30 分钟。

| long02 截点 | 已发 / 成功 / 取消 / 在途 | 10 cm 内停稳 | 里程 | 最大 TF 年龄 |
|---|---:|---:|---:|---:|
| [600.00 秒](long02/checkpoint_600.json) | 38 / 37 / 0 / 1 | 37/37 | 73.77 m | 170 ms |
| [1200.04 秒](long02/checkpoint_1200.json) | 66 / 64 / 1 / 1 | 64/64 | 137.42 m | 270 ms |
| 1332.33 秒（本地 `long02/summary-arrivals.csv`） | 69 / 65 / 4 / 0 | 65/65 | 145.84 m | 310 ms |

末段观测（本地 `long02/trace.csv`）中，G1336.91 车端触发保护，G1336.92 最近一次 TF 仍是 G1336.61，G1336.95 才收到新时间戳。全程 Nav2 报 24 次变换过旧。146 段 TF 年龄至少 200 ms 的记录中仅 28 段（本地 `long02/tf_windows.csv`）与地图收件相邻。末次扫描所在发布周期（本地 `long02/projection.csv`）的图锁等待峰值为 0 微秒，扫描自身工作时间峰值 271.665 ms。整轮锁内快照最长 9.653 ms，锁外重绘最长 239 ms。故需继续缩短扫描匹配本身的尾延迟。

分段计时（本地 `long02/timings.csv`）以地图捕获时刻分组。scan_work 和 scan_wait 取相邻两次提交之间的扫描峰值，P95 对这些峰值计算。最后的慢扫描在任务截止后的下一张图中才打印，计入整轮日志统计（本地 `long02/projection.json`）。commit 包含等待重新获取图锁与发布耗时，不能当作整段持锁时间。

**[long03](long03/summary.json) · 06b。** 前 [600.02 秒](long03/checkpoint_600.json)行程 72.16 m，35 单成功并在 10 cm 内停稳，另 1 单在途，TF 年龄最大 140 ms。全程 1,114.35 秒，行程 128.83 m，完整 9 圈。63 单中 61 单成功并在 10 cm 内停稳，最大 5.01 cm。第 56 单超时取消时，估计尚距目标 10.56 cm。第 63 单因保护取消。20,528 个控制周期中 1 次失期，最长间隔 80 ms，Nav2 报 6 次变换过旧。四个主进程均正常退出，无车体接触。

G1118.91 观测到（本地 `long03/trace.csv`）的 TF 时间仍为 G1118.61，车端按 300 ms 时限锁停。对应导航日志（本地 `long03/nav.log`）中，第 1008 号节点相邻扫描连边耗时 244.458 ms，回环检查仅 3.573 ms。扫描总工作峰值 259.329 ms。连边阶段的 P95 在四段记录（本地 `long03/timings.csv`）中从 43.10 ms 增长到 82.61、136.47、200.02 ms。遍历地图越多，同一位置待匹配的历史链越多。这一现象促使我们在 06c 加快每次匹配的网格处理。各节点未单独记录仿真时间，分段统计按首次包含该索引的地图快照归组。

### 06b 与 06c 的首个 300 秒

| 指标 | [long03](long03/checkpoint_300.json) | [long04](long04/checkpoint_300.json) |
|---|---:|---:|
| 行程 / 已纳入图的节点 | 37.51 m / 295 | 37.33 m / 293 |
| 10 cm 内停稳 / 成功 / 在途 | 18 / 18 / 1 | 18 / 18 / 1 |
| 相邻连边耗时 P95（本地 `long03/timings_300.csv`） | 43.10 ms | 12.40 ms（本地 `long04/timings_300.csv`） |
| 扫描工作峰值的 P95 / 最大值 | 52.85 / 60.64 ms | 16.66 / 35.64 ms |
| TF 年龄最大值 | 90 ms | 60 ms |
| 位姿图校正次数 | 3 | 1 |
| SLAM 平面误差 P95 | 4.50 cm | 4.96 cm |
| 最大停稳位置误差 | 4.77 cm | 7.12 cm |

前 300 秒显示 06c 的处理尾延迟缩短。两次的校正次数、轨迹和调度不同，定位误差也没有同步缩小。

## 复现步骤

在主机现有 ROS 仿真环境内，以下命令从 rosorin_sim_ws 执行。只在需要重新构建、且没有试验加载这批库时执行三条构建命令。脚本使用项目已有源码和构建环境的私有副本。[ros.sh](../../../ros.sh) 在显式设置 ROSORIN_FLEET_STOP=1 和 ROSORIN_SLAM_SNAPSHOT=1 时只读挂载 06a，另加 ROSORIN_KARTO_FAST=1 选择 06b，ROSORIN_SMEAR=1 优先选择 06c。未打开开关时继续使用原绑定。

```bash
cd /home/zhuyulab/ns3-workspace/rosorin_sim_ws
/usr/bin/python3 -B study/deploy06/slam/build.py
/usr/bin/python3 -B study/deploy06/slam/fast/build.py
taskset -c 67-69 /usr/bin/python3 -B study/deploy06/slam/smear/build.py
```

历史执行命令如下。工单名已存在，复测须换新名字并确保对应域和端口空闲。前三次长窗为保留的失败记录，复现最终版只执行最后一条长窗命令。

```bash
d=study/deploy06/endurance
bash "$d/start.sh" check01 verify
bash "$d/start.sh" long01
bash "$d/ram.sh" long02
ROSORIN_KARTO_FAST=1 bash "$d/ram.sh" long03
bash "$d/smear.sh" long04
```

long04 使用当时的独立启动器（本地 `long04/smear.sh`），从当时的 ros.sh（本地 `long04/ros-before-smear.sh`）中仅替换私有 Karto 只读挂载路径。现在的 [smear.sh](smear.sh) 直接调用集成开关。同一进程路径的挂载文件已核对。两种方式都将 ROSORIN_SMEAR 和 ROSORIN_FIXED_GYRO 设为 1。

[ram.sh](ram.sh) 在 ros.sh 清理环境后传入 ROSORIN_FIXED_GYRO=1，进程使用 taskset -c 14-19,34-39。[private.sh](private.sh) 在专有临时目录启动原始 1800 秒任务，以独立观察进程[核实已加载文件、CPU 亲和性和滤波开关](witness.py)，结束后回存。外层的 .status 是 ROS 命令返回码，exit.json 记录四个主进程的退出状态，任务是否跑满需另看 events.jsonl 末行及 projection.json。任一目标的实际停稳与位置结果见 summary-arrivals.csv。

06b 的独立短时对照使用域 88，仅修改试验时长。以下为这次仿真的执行命令和评分入口。

```bash
d=study/deploy06/endurance
sed 's/^duration=1800$/duration=135/' study/deploy05/endurance/run.py > "$d/probe-b.py"
ROS_DOMAIN_ID=88 GAZEBO_MASTER_URI=http://127.0.0.1:11588 \
  ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 \
  ROSORIN_SLAM_SNAPSHOT=1 ROSORIN_KARTO_FAST=1 ./ros.sh env \
  ROSORIN_FIXED_GYRO=1 ROSORIN_CHECK_GRID=1 ROSORIN_CHECK_KARTO=1 \
  taskset -c 64-71 xvfb-run -a python3 -B "$d/probe-b.py" "/media/$d/check-b01"
/usr/bin/python3 -B "$d/projection.py" "$d/check-b01" verify
```

离线评分只提取已真实达到的截点。将 long03 换成新工单名，未到相应秒数时省略该截点。最后一份 summary 还包含预算截止后的停车和锁存。

```bash
cd study/deploy06/endurance
trial=long04
base=../../deploy05/endurance
export OPENBLAS_NUM_THREADS=1
for t in 300 600 1200 1800
do
  /usr/bin/python3 -B "$base/analyze.py" "$trial" "$t"
  /usr/bin/python3 -B inspect_run.py "$trial" "$t"
done
/usr/bin/python3 -B "$base/analyze.py" "$trial"
/usr/bin/python3 -B "$base/angular.py" "$trial"
/usr/bin/python3 -B "$base/tf_windows.py" "$trial"
/usr/bin/python3 -B "$base/plot.py" "$trial"
/usr/bin/python3 -B inspect_run.py "$trial"
/usr/bin/python3 -B plot_timing.py long02 long03 long04
```
