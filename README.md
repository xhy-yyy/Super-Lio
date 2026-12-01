# Super-LIO

Super-LIO 是一套紧耦合激光惯性里程计。本仓库面向 ROS 2 与 Livox MID360，利用内置 IMU 估计扫描期间的运动，再将点云与局部地图配准，估计传感器在局部世界坐标系 `world` 下的六自由度位姿。激光帧尾的融合位姿用于发布去畸变点云和更新轨迹。在相邻激光帧之间，系统按 IMU 采样时刻输出预测位姿。

![Super-LIO 激光惯性状态估计与地图更新流程](docs/system_overview.png)

## 状态估计与地图表示

**扫描时序与运动补偿。** 每帧的结束时刻由消息头时间戳与原始点集中的最大 `offset_time` 确定。系统将 IMU 测量插值至帧尾，根据帧内运动轨迹将各点变换到帧尾 IMU 坐标系，再对去畸变点云做体素降采样。因此，即使帧内最后采集的点被距离过滤剔除，里程计仍使用原始扫描的结束时刻。

**局部地图与数据关联。** OctVox 将每个地图体素划分为 8 个子体素，每个非空子体素保存一个代表点。重复观测按测距加权融合，近距离观测具有更高权重。配准时，启发式近邻搜索（HKNN）根据查询点所在的子体素分组访问候选区域。若已找到的 5 个近邻与查询点的最大距离小于剩余区域的距离下界，搜索即可提前结束。[Super-LIO 原论文](https://arxiv.org/abs/2509.05723)

**点到平面的迭代更新。** 迭代误差状态卡尔曼滤波器（IESKF）以 IMU 传播结果为先验，利用扫描点到地图局部平面的有符号距离校正状态。对同一帧的后续迭代，系统根据子体素边界及候选点的距离差计算可复用半径。查询点位移小于该半径时，沿用已有近邻和平面系数，仍按当前位姿重新计算残差、雅可比矩阵及 Huber 权重。滤波更新通过后，系统将当前帧并入地图。

## MID360 的初始化与观测约束

- **初始竖直方向。** 系统从静止 IMU 样本估计重力方向和陀螺仪零偏，再用起始位置附近的水平地面法向校正竖直方向。地面法向不可靠时，系统尝试用水平顶面确定竖直方向。两者均未通过几何检验时，沿用静止加速度计给出的初值。启用安装倾角标定时，系统以水平停放的机体为基准，估计并补偿传感器相对机体的横滚和俯仰。
- **激光观测质量。** 近邻点须满足局部平面拟合容差。对通过几何筛选的观测，Huber 权重限制大残差的贡献。有效内点达到数量下限但占比偏低时，滤波器降低整帧观测权重。内点数低于下限时，跳过该帧的激光校正和地图更新。
- **IMU 采样间断。** 相邻 IMU 样本间隔超过阈值时，系统保留间断两端的测量，用于帧尾插值，并按缺失时长增大姿态、位置和速度的预测协方差。间断期间仍可用有效的激光观测校正状态。

## 安装与编译

以下命令适用于 Ubuntu 22.04、ROS 2 Humble 和支持 C++20 的编译器。先按驱动仓库说明构建 `~/ws_livox`，供里程计编译和运行时加载 `livox_ros_driver2` 及其消息类型。[Livox 驱动构建说明](https://github.com/xhy-yyy/ws_livox)

```bash
sudo apt install build-essential python3-colcon-common-extensions \
  libeigen3-dev libpcl-dev libgoogle-glog-dev libtbb-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-ros2launch

source /opt/ros/humble/setup.bash
source ~/ws_livox/install/local_setup.bash

mkdir -p ~/ws_super/src
git clone --branch ros2 https://github.com/xhy-yyy/Super-Lio.git ~/ws_super/src/Super-LIO
cd ~/ws_super
colcon build --executor sequential --packages-up-to super_lio
source install/setup.bash
```

## 启动 MID360

按实际网络配置填写驱动配置文件 `MID360_config.json` 中的主机与雷达 IP。默认启用安装倾角标定，初始化期间应将机体水平、静止放置。视野内的水平地面或顶面可为重力对齐提供几何约束。在第一个终端启动驱动，以 `CustomMsg` 格式发布带逐点时间偏移的扫描数据。

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/local_setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

在第二个终端启动里程计。默认关闭 RViz，TBB 并行度上限为 4。需要查看轨迹与点云时，可加上 `rviz:=true`。需要由 TBB 自动调度时，可加上 `tbb_threads:=0`。

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/local_setup.bash
source ~/ws_super/install/local_setup.bash
ros2 launch super_lio Livox_mid360.launch.py
```

在已加载工作区的 Bash 终端中，输入 `ros2 launch super_lio L` 后按 Tab 可补全启动文件名。

### ROS 2 话题与坐标系

位姿和轨迹均以局部 `world` 为参考系。节点随激光帧发布 `world → imu` 变换。接入下游模块时，应按所需的位姿参考点（IMU 或机体）和更新时间（激光帧尾或 IMU 采样时刻）选择话题。

| 方向 | 话题 | 消息类型 | 数据含义 |
| --- | --- | --- | --- |
| 输入 | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | 原始扫描点及逐点时间偏移 |
| 输入 | `/livox/imu` | `sensor_msgs/msg/Imu` | 内置 IMU 的角速度和线加速度 |
| 输出 | `/lio/odom` | `nav_msgs/msg/Odometry` | 激光校正后的 IMU 位姿，时间戳为扫描帧尾 |
| 输出 | `/lio/imu/odom` | `nav_msgs/msg/Odometry` | IMU 坐标系原点在 `world` 下的预测位姿，按 IMU 采样时刻更新，默认关闭 |
| 输出 | `/lio/robo/odom` | `nav_msgs/msg/Odometry` | 应用机体外参后的预测位姿，与 IMU 采样时间戳一致 |
| 输出 | `/lio/path` | `nav_msgs/msg/Path` | 按位移采样的历史融合轨迹 |
| 输出 | `/lio/cloud_world` | `sensor_msgs/msg/PointCloud2` | 变换至 `world` 的单帧去畸变点云，与对应的 `/lio/odom` 使用相同时间戳 |
| 输出 | `/mavros/vision_pose/pose` | `geometry_msgs/msg/PoseStamped` | 激光帧尾的机体位姿，由 `lio.output.robot` 控制 |

### MID360 配置参数

下表列出 MID360 启动配置中的主要参数。单帧降采样和地图分辨率分别控制参与配准的扫描点密度与地图的空间粒度。两者可独立设置，当前均为 0.25 m。[MID360 配置文件](src/super_lio/config/livox_360.yaml)

| 参数 | 配置值 | 含义 |
| --- | --- | --- |
| `lio.sensor.blind` / `lio.sensor.maxrange` | `0.5` / `60.0` m | 仅保留测距严格位于两阈值之间的点 |
| `lio.sensor.voxel_fliter_size` | `0.25` m | 单帧降采样的体素边长，当前配置取体素内点的质心参与配准 |
| `lio.hash_map.vox_resolution` | `0.25` m | OctVox 地图体素边长，对应子体素边长为 0.125 m |
| `lio.kf.init_level_by_ground` / `lio.kf.init_level_by_ceiling` | `true` / `true` | 初始化时依次尝试地面与顶面法向，校正竖直方向 |
| `lio.extrinsic.auto_mount_tilt` | `true` | 以水平静止机体为基准估计安装倾角，用于机体位姿输出 |
| `lio.output.level_by_gravity` | `true` | 按估计的重力方向调平输出位姿和点云 |
| `lio.output.map` / `lio.output.dense` | `true` / `true` | 发布世界系单帧点云，默认使用降采样前的去畸变点集 |
| `lio.output.imu_odom` | `false` | 启动时设为 `true` 可发布 `/lio/imu/odom` |
| `lio.output.robot` | `true` | 发布供 MAVROS 接收的机体位姿 |
| `lio.output.log_pose` | `true` | 有融合位姿输出时，约每秒记录一次位置（m）和航向角（°） |

按上述方式构建时，节点从安装目录读取配置。修改源码中的 YAML 后，在 `~/ws_super` 重新执行构建命令并重启里程计。

## 论文与许可证

本仓库基于 Liansheng Wang 等人的 Super-LIO ROS 2 实现，采用 GPL-3.0 许可证。引用算法时请使用以下论文条目。[上游 ROS 2 仓库](https://github.com/Liansheng-Wang/Super-LIO/tree/ros2) · [IEEE 论文](https://doi.org/10.1109/LRA.2026.3653372) · [许可证全文](LICENSE)

```bibtex
@article{wang2026superlio,
  title   = {Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy},
  author  = {Wang, Liansheng and Zhang, Xinke and Li, Chenhui and He, Dongjiao and Pan, Yihan and Yi, Jianjun},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2026},
  volume  = {11},
  number  = {3},
  pages   = {2666--2673},
  doi     = {10.1109/LRA.2026.3653372}
}
```
