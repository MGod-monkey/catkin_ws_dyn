# EGO-Planner 动态避障工作空间

> **提示** 搭配可视化软件 [explore_system](https://github.com/MGod-monkey/explore_system) 使用，效果更佳哦！

本工程使用 ROS 1 和 catkin，提供四旋翼局部建图、动态障碍物检测和轨迹重规划。规划器接收机体里程计、深度图和动态障碍物状态，输出多项式轨迹。轨迹服务器将轨迹采样成 `quadrotor_msgs/PositionCommand`，经外部 `px4ctrl` 和 MAVROS 交给 PX4 执行。

| ROS 包 | 代码目录 | 职责 |
| --- | --- | --- |
| `ego_planner` | [src/planner/plan_manage](src/planner/plan_manage) | 规划状态机、重规划和轨迹服务器 |
| `plan_env`、`path_searching`、`traj_opt` | [src/planner](src/planner) | 栅格地图、路径搜索和轨迹优化 |
| `onboard_detector` | [src/onboard_detector](src/onboard_detector) | 深度图检测与跟踪，发布动态障碍物状态 |
| `dynamic_predictor` | [src/dynamic_predictor](src/dynamic_predictor) | 结合检测器运行障碍物运动预测。规划器直接订阅 `/onboard_detector/states` |
| `gazebo_sim` | [src/gazebo_playground](src/gazebo_playground) | Gazebo Classic 场景、IRIS/D435 模型和仿真插件 |

## 1. 安装依赖并编译

以下以 **Ubuntu 20.04、ROS Noetic、Gazebo Classic 11** 为环境，假设工程位于 `~/catkin_ws_dyn`。请先安装 ROS Noetic 并配置对应的 apt 软件源。仿真需要 PX4 SITL 源码和外部 `px4ctrl` 工作空间才能执行完整飞行。实机使用 PX4 飞控、RealSense 驱动及与飞机匹配的 VINS 和 `px4ctrl` 配置。 [ROS Noetic 安装文档](https://mirrors.osuosl.org/pub/ros/ros_wiki_mirror/noetic%282f%29Installation.html)

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev libopencv-dev libpcl-dev \
  libarmadillo-dev libboost-system-dev libboost-filesystem-dev \
  qtbase5-dev qtdeclarative5-dev gazebo11 libgazebo11-dev \
  ros-noetic-gazebo-ros-pkgs ros-noetic-control-msgs ros-noetic-vision-msgs \
  ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-image-transport \
  ros-noetic-rviz ros-noetic-roslint ros-noetic-cmake-modules

sudo apt install ros-noetic-mavros ros-noetic-mavros-extras
sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
```

MAVROS 需要 GeographicLib 数据集，安装命令见 [PX4 的 MAVROS 安装文档](https://docs.px4.io/v1.13/en/ros/mavros_installation)。

```bash
source /opt/ros/noetic/setup.bash
cd ~/catkin_ws_dyn

# 先生成飞控接口消息，再编译整个工作空间，与 shfiles/make.sh 一致
catkin_make --pkg quadrotor_msgs -DCMAKE_BUILD_TYPE=Release
catkin_make -DCMAKE_BUILD_TYPE=Release

source devel/setup.bash
rospack find ego_planner
rospack find gazebo_sim
rosmsg show quadrotor_msgs/PositionCommand
```

内存有限时，在两条 `catkin_make` 命令末尾加 `-j2 -l2`。包清单还保留了旧的 `cmake_utils`、`multi_map_server` 依赖声明。若另行使用 `rosdep`，这两个键无法解析时，可先核对上面的依赖清单，再使用 `--skip-keys "cmake_utils multi_map_server"`。

每个新终端都要加载工作空间。需要 VINS 或 `px4ctrl` 时，先加载相应工作空间，再加载本工程。如果两个工作空间都带有 `quadrotor_msgs`，请确认控制器编译时使用的 `PositionCommand` 和 `TakeoffLand` 消息定义与本工程一致。

```bash
source /opt/ros/noetic/setup.bash
# 如需外部节点，先 source 实际外部工作空间的 devel/setup.bash
source ~/catkin_ws_dyn/devel/setup.bash --extend
```

## 2. 在 Gazebo 中运行

### 启动 PX4 SITL、Gazebo 和 MAVROS

准备采用 `Tools/setup_gazebo.bash` 和 `Tools/sitl_gazebo` 目录布局的 PX4 源码，含子模块和编译工具链。下面以原版 PX4 v1.12.3、源码目录 `~/PX4-Autopilot` 为例。示例用该版本自带的 launch 读取编译生成的 PX4 启动配置，并传入本工程的模型和场景。该版本的单机 SITL 端口为 MAVROS 14540、PX4 14580。 [PX4 Ubuntu 工具链](https://docs.px4.io/v1.12/en/dev_setup/dev_env_linux_ubuntu) · [PX4 ROS 与 Gazebo 仿真文档](https://docs.px4.io/v1.12/en/simulation/ros_interface) · [PX4 v1.12.3 端口配置](https://github.com/PX4/PX4-Autopilot/blob/v1.12.3/ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink)

```bash
# 仅在尚未准备 PX4 源码时执行
git clone --branch v1.12.3 --recursive https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
```

```bash
WS=~/catkin_ws_dyn
PX4_DIR=~/PX4-Autopilot
source "$WS/devel/setup.bash" --extend

# 在 PX4 源码目录中执行。已有 SITL 构建产物可跳过 make
cd "$PX4_DIR"
DONT_RUN=1 make px4_sitl_default gazebo
source "$PX4_DIR/Tools/setup_gazebo.bash" "$PX4_DIR" "$PX4_DIR/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR:$PX4_DIR/Tools/sitl_gazebo"

SIM_ASSETS="$WS/src/gazebo_playground/gazebo"
export GAZEBO_RESOURCE_PATH="$SIM_ASSETS:${GAZEBO_RESOURCE_PATH:-}"
export GAZEBO_MODEL_PATH="$SIM_ASSETS/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$WS/devel/lib:${GAZEBO_PLUGIN_PATH:-}"

roslaunch px4 mavros_posix_sitl.launch paused:=false \
  fcu_url:=udp://:14540@localhost:14580 \
  sdf:="$SIM_ASSETS/models/iris_d435/iris_d435.sdf" \
  world:="$SIM_ASSETS/worlds/simple_box/simple_box_dynamic_one_box.world"
```

示例场景中的移动球使用本工程编译的 `libparabolic_motion_plugin.so`，启动约 50 秒后开始移动。若已有与本工程仿真脚本匹配的 PX4 工作空间，也可运行 `roslaunch gazebo_sim gazebo_sim_dyn.launch paused:=false`。该入口从 PX4 源码的 `ROMFS/px4fmu_common` 读取启动配置，默认 MAVROS 和 PX4 端口分别为 24540 和 34580，并加载走廊场景。场景中的行人需要外部 `libobstaclePathPlugin.so`，将其所在目录加入 `GAZEBO_PLUGIN_PATH`，或用 `world:=...` 指向上面的示例场景。 [gazebo_sim_dyn.launch](src/gazebo_playground/launch/gazebo_sim_dyn.launch)

在另一个已加载工作空间的终端检查状态。逐条运行 `rostopic hz`，看到稳定频率后按 Ctrl+C 退出。确认 `connected: True` 且里程计和深度图持续更新后，继续启动规划链路。

```bash
rostopic echo -n 1 /mavros/state
rostopic hz /mavros/local_position/odom
rostopic hz /camera/depth_aligned_to_color_and_infra1/image_raw
```

### 启动规划与可视化

以下命令分别在不同终端运行。

```bash
# 仿真障碍物真值来自 /gazebo/model_states，并由节点发布到 /onboard_detector/states
roslaunch dynamic_predictor predictor_with_fake_detector.launch

# 单机规划、轨迹采样和里程计可视化
roslaunch ego_planner single_run_in_gazebo.launch

# RViz，使用 world 固定坐标系
roslaunch ego_planner rviz.launch
```

验证深度检测时，可改为启动 `roslaunch onboard_detector run_detector.launch`。同一次运行只启动一个 `/onboard_detector/states` 发布源。

要让仿真飞机跟踪轨迹，在已加载外部控制器工作空间的终端运行 `roslaunch px4ctrl run_node.launch`，这也是 [ego_gazebo.sh](shfiles/ego_gazebo.sh) 调用的入口。控制器需接收 `/position_cmd` 和 SITL 里程计。若安装的 `px4ctrl` 版本只提供实机入口 `run_ctrl.launch`，需要为它准备仿真配置，将 `~odom` 接到 `/mavros/local_position/odom`、`~cmd` 接到 `/position_cmd`，并确认其仿真起降条件。没有控制器时，可以在 RViz 中检查地图与规划结果。

1. 如已验证仿真控制器的起降接口，使用 `bash ~/catkin_ws_dyn/shfiles/takeoff.sh` 起飞并等待悬停。
2. 在 RViz 选择 **2D Nav Goal**，在可通行区域点击并拖动。默认 `flight_type:=1`，规划器从 `/move_base_simple/goal` 读取 XY，目标 Z 固定为世界坐标系中的 1.0 米。
3. 查看 `/planning/trajectory` 和 `/position_cmd`。结束飞行用 `bash ~/catkin_ws_dyn/shfiles/land.sh`，确认着陆后再停止节点。

使用预设航点时设置 `flight_type:=2`，通过 `point_num` 和 `target0_x`、`target0_y`、`target0_z` 等参数设置最多 5 个航点。在默认仿真配置下，这种模式有里程计和有效航点后即可开始规划。

使用预建地图时，在对应仿真场景中给规划 launch 增加 `use_prebuilt_map:=true` 和 `prebuilt_map_path:=绝对路径`。仓库提供 [corridor.pcd、tunnel.pcd 和 outdoor.pcd](src/planner/plan_manage/maps)。坐标原点和方向须与当前场景及里程计一致。设置后，规划器地图模块会停用实时深度和点云输入，因此新出现的静态障碍物不会进入地图。

## 3. 在实机上运行

当前分支提供实机驱动启动参考 [rspx4.sh](shfiles/rspx4.sh)。完整部署需要外部 `vins`、`px4ctrl`、机体标定和飞控配置。以下按 RealSense + VINS + MAVROS + PX4 的组合说明。外部包的参考入口见 [Fast-Drone-250 实机文档](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/readme.md)。

### 配置相机、定位与控制器

1. 安装 ROS 1 RealSense 驱动及与设备匹配的 librealsense，例如 Noetic 下的 `ros-noetic-realsense2-camera`。Fast-Drone-250 示例使用两路红外图和飞控的 `/mavros/imu/data_raw`。将相机分辨率、图像话题和 IMU 话题与本机 VINS 标定文件对齐，并把 VINS 的 `output_path` 改为本机可写目录。 [VINS 示例配置](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/src/realflight_modules/VINS-Fusion/config/fast_drone_250.yaml)
2. 在同一时钟和世界坐标系下接通规划器、动态检测器和控制器的里程计。以下示例使用 `/vins_fusion/imu_propagate`，与 Fast-Drone-250 的 `run_ctrl.launch` 一致。若改用 MAVROS 里程计，三处都要核对话题和坐标系。若 PX4 依赖外部视觉定位，也要在飞控上验证外部定位已被接收和融合。 [控制器里程计配置](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/src/realflight_modules/px4ctrl/launch/run_ctrl.launch) · [PX4 外部定位接入文档](https://docs.px4.io/v1.13/en/ros/external_position_estimation)
3. 使用本机的深度图和相机标定。示例话题为 `/camera/depth/image_rect_raw`，以 `rostopic list` 为准。若使用对齐到彩色图的深度流，使用与该流对应的相机内参。

在 [规划器 launch 目录](src/planner/plan_manage/launch)中复制现有单机 launch 作为实机配置，便于保留仿真参数。

```bash
cd ~/catkin_ws_dyn
cd src/planner/plan_manage/launch
cp -n single_run_in_gazebo.launch single_run_in_real.launch
```

| 配置文件 | 实机需核对的设置 |
| --- | --- |
| `single_run_in_real.launch` | 将 `odom_topic` 设为实际机体里程计、`depth_topic` 设为实际深度图。`cmd_topic` 与控制器一致，示例为 `/position_cmd`。更新传给 include 的 `fx`、`fy`、`cx`、`cy`，按实测能力设置速度和加速度。原文件中这些参数用 `value=` 固定，需要在文件内修改 |
| [advanced_param_gazebo.xml](src/planner/plan_manage/launch/include/advanced_param_gazebo.xml) | 核对 `grid_map/k_depth_scaling_factor`、障碍膨胀和地图范围。要为实机独立调参时，复制这份 include 并让实机 launch 引用副本。默认 `grid_map/pose_type=2` 使用深度图和机体里程计同步；建图节点可从 `/vins_fusion/extrinsic` 读取相机到机体的外参。确认外参对应实际输入的深度光学坐标系 |
| [onboard_detector/cfg/detector_param.yaml](src/onboard_detector/cfg/detector_param.yaml) | 在 `localization_mode: 1` 下设置 `odom_topic`，更新 `depth_image_topic`、`aligned_depth_image_topic`、`color_image_topic`、分辨率、内参、深度尺度及 `body_to_camera` 和 `body_to_camera_color` |
| 外部 VINS、PX4 和 `px4ctrl` | 校准相机与 IMU，配置串口、定位来源、机体参数及 Offboard 失联保护。确保飞手可通过遥控器接管 |

### 按顺序启动和验收

先拆桨联调。使用实机的 ROS master，确认 `/use_sim_time` 未启用。每条 launch 分别在已加载所需工作空间的终端运行。先启动驱动，再核对飞控连接和定位，随后启动检测、规划与控制器。

```bash
# 1. 相机与飞控示例。用本机标定分辨率、实际串口路径及波特率替换示例值
roslaunch realsense2_camera rs_camera.launch enable_infra1:=true enable_infra2:=true \
  infra_width:=640 infra_height:=480
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:57600

# 2. 使用已针对本机标定的 VINS 配置
roslaunch vins fast_drone_250.launch

# 3. 检测、规划、可视化
roslaunch onboard_detector run_detector.launch
roslaunch ego_planner single_run_in_real.launch flight_type:=1
roslaunch ego_planner rviz.launch

# 4. 运行按本机调校的控制器
roslaunch px4ctrl run_ctrl.launch
```

驱动启动后检查 `/mavros/state` 的 `connected`、里程计和深度图的频率与时间戳。缓慢移动机体，在 RViz 检查里程计方向、障碍物方向和距离。若地面站与机载机分开，确认两个终端使用同一 ROS master，且双方可访问彼此的 ROS 节点地址。

```bash
rostopic echo -n 1 /mavros/state
rostopic hz /mavros/imu/data_raw
rostopic hz /mavros/imu/data
rostopic hz /vins_fusion/imu_propagate
rostopic hz /camera/depth/image_rect_raw
rostopic info /onboard_detector/states
rostopic info /position_cmd
```

检查 `/onboard_detector/states` 的发布者是机载检测节点，且 `/position_cmd` 的发布者是 `traj_server`、订阅者包含 `px4ctrl`。地面联调时检查规划器到控制器的链路，并按机体要求确认遥控接管、定位异常及 Offboard 失联时的飞控行为。 [PX4 失效保护配置](https://docs.px4.io/v1.13/en/config/safety)

在合适的试飞场地，先按本机控制器的流程起飞并验证悬停。按本机遥控器映射允许轨迹跟随，再通过 RViz 的 **2D Nav Goal** 发近距离目标。发点前确认当前代码固定的 1.0 米目标高度适合现场。若控制器已配置并验证自动起降，可用下列脚本发送一次请求。使用 Fast-Drone-250 控制器时，发送降落请求前等轨迹结束，并确认控制器已回到 `AUTO_HOVER`。落地并确认电机已上锁后再停止节点。 [PX4Ctrl 状态机](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/src/realflight_modules/px4ctrl/src/PX4CtrlFSM.cpp)

```bash
# 起飞请求，takeoff_land_cmd=1
bash ~/catkin_ws_dyn/shfiles/takeoff.sh

# 飞行结束后发送降落请求，takeoff_land_cmd=2
bash ~/catkin_ws_dyn/shfiles/land.sh
```

若实机采用预设航点，建议在实机 include 中设置 `fsm/realworld_experiment=true` 并使用 `flight_type:=2`。此时状态机等待发往 `/traj_start_trigger` 的 `geometry_msgs/PoseStamped`。手动点选模式由有效的新目标触发。 [状态机实现](src/planner/plan_manage/src/ego_replan_fsm.cpp)

## 4. 常见问题

| 现象 | 检查项 |
| --- | --- |
| 找不到 `ego_planner`、`gazebo_sim` 或自定义消息 | 在当前终端加载本工程的 `devel/setup.bash`，并检查上面的编译命令是否成功 |
| 找不到 `px4`、`px4ctrl` 或 `vins` | 分别检查 PX4 的 `ROS_PACKAGE_PATH`、SITL 构建产物及外部工作空间的环境。仓库里的 `shfiles/run.sh` 调用 `fapp_planner`，本分支的规划入口是 `ego_planner` |
| 已连接飞控但缺少深度图或地图 | 检查深度插件或相机驱动、实际话题、深度图和里程计的时间戳及内外参。仿真另外检查 `GAZEBO_PLUGIN_PATH` |
| 发布目标后没有 `/position_cmd` | 依次检查里程计、目标话题 `/move_base_simple/goal`、规划心跳 `/traj_server/heartbeat` 和轨迹 `/planning/trajectory`。轨迹服务器收到心跳和有效轨迹后才发布指令 |
| 有 `/position_cmd` 但飞机没有跟踪 | 核对 `rostopic info /position_cmd`、控制器的里程计与指令订阅、当前飞控模式和控制器的起飞或接管条件 |
| PCD 地图位置错误或为空 | 检查 `prebuilt_map_path` 是否是可读的绝对路径，并在 RViz 检查地图与当前 `world` 坐标系是否对齐 |

默认的规划性能统计输出到 `~/traj_data`，包括逐次规划和按目标汇总的 CSV 文件。 [统计实现](src/planner/plan_manage/src/performance_logger.cpp)
