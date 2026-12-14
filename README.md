# 基于视觉的无人机动态避障

> **提示** 搭配可视化软件 [explore_system](https://github.com/MGod-monkey/explore_system) 使用，效果更佳哦！

本项目将深度相机建图、动态障碍物检测和 EGO-Planner 重规划接入 PX4，支持 Gazebo 仿真和实机运行。

## 1. 快速编译

环境为 Ubuntu 20.04、ROS Noetic、Gazebo Classic 11。以下假设仓库位于 `~/catkin_ws_dyn`。

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev libopencv-dev libpcl-dev \
  libarmadillo-dev libboost-system-dev libboost-filesystem-dev \
  qtbase5-dev qtdeclarative5-dev gazebo11 libgazebo11-dev \
  ros-noetic-gazebo-ros-pkgs ros-noetic-control-msgs ros-noetic-vision-msgs \
  ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-image-transport \
  ros-noetic-rviz ros-noetic-roslint ros-noetic-cmake-modules \
  ros-noetic-mavros ros-noetic-mavros-extras
sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh

source /opt/ros/noetic/setup.bash
cd ~/catkin_ws_dyn
bash shfiles/make.sh
source devel/setup.bash
```

每开一个新终端，先执行 `source ~/catkin_ws_dyn/devel/setup.bash`。需要外部 `px4ctrl` 或 `vins` 时，先加载外部工作空间，再用 `source ~/catkin_ws_dyn/devel/setup.bash --extend` 加载本工程。

## 2. 仿真运行

**终端 1** 启动 PX4 SITL 和 Gazebo。以下以源码位于 `~/PX4-Autopilot` 的 PX4 v1.12.3 为例。首次运行请先准备源码、子模块和编译工具链。 [PX4 仿真配置](https://docs.px4.io/v1.12/en/simulation/ros_interface)

```bash
PX4_DIR=~/PX4-Autopilot
WS=~/catkin_ws_dyn
SIM="$WS/src/gazebo_playground/gazebo"

cd "$PX4_DIR"
DONT_RUN=1 make px4_sitl_default gazebo
source Tools/setup_gazebo.bash "$PX4_DIR" "$PX4_DIR/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR:$PX4_DIR/Tools/sitl_gazebo"
export GAZEBO_MODEL_PATH="$SIM/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_RESOURCE_PATH="$SIM:${GAZEBO_RESOURCE_PATH:-}"
export GAZEBO_PLUGIN_PATH="$WS/devel/lib:${GAZEBO_PLUGIN_PATH:-}"

roslaunch px4 mavros_posix_sitl.launch fcu_url:=udp://:14540@localhost:14580 \
  sdf:="$SIM/models/iris_d435/iris_d435.sdf" \
  world:="$SIM/worlds/simple_box/simple_box_dynamic_one_box.world"
```

确认 `/mavros/state` 显示已连接后，在 **终端 2、3、4** 分别运行以下命令。

```bash
roslaunch dynamic_predictor predictor_with_fake_detector.launch
roslaunch ego_planner single_run_in_gazebo.launch
roslaunch ego_planner rviz.launch
```

在 RViz 用 **2D Nav Goal** 发送目标，默认目标高度为 `world` 坐标系的 Z=1 米。要让仿真飞机跟踪轨迹，先启动外部仿真控制器 `roslaunch px4ctrl run_node.launch`，接入 SITL 里程计和 `/position_cmd`，等飞机起飞并悬停后再发点。

## 3. 实机运行

安装 RealSense 驱动 `sudo apt install ros-noetic-realsense2-camera`，并准备已适配本机的外部 VINS 和 `px4ctrl`。复制 [single_run_in_gazebo.launch](src/planner/plan_manage/launch/single_run_in_gazebo.launch) 为同目录下的 `single_run_in_real.launch`，填入实际的 `odom_topic`、`depth_topic` 和相机内参，确认 `cmd_topic` 与控制器订阅一致。在 [检测配置](src/onboard_detector/cfg/detector_param.yaml) 中填写相同的里程计和相机话题，以及实际内外参。 [Fast-Drone-250 实机配置参考](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/readme.md)

以 `/vins_fusion/imu_propagate`、`/camera/depth/image_rect_raw` 和 `/position_cmd` 为例，以下每条 `roslaunch` 在独立终端按顺序运行。相机分辨率、飞控串口和波特率按本机配置替换。

```bash
roslaunch realsense2_camera rs_camera.launch enable_infra1:=true enable_infra2:=true \
  infra_width:=640 infra_height:=480
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:57600
roslaunch vins fast_drone_250.launch

roslaunch onboard_detector run_detector.launch
roslaunch ego_planner single_run_in_real.launch
roslaunch ego_planner rviz.launch
roslaunch px4ctrl run_ctrl.launch
```

先拆桨检查定位、深度图和控制器订阅。确认飞手可接管、Offboard 失联保护正常后再试飞。悬停稳定后，允许控制器跟踪轨迹，再用 RViz 发近距离目标。使用自动降落时，等轨迹结束并确认控制器回到悬停状态，再发送降落请求。 [PX4 失效保护](https://docs.px4.io/v1.13/en/config/safety) · [PX4Ctrl 状态机](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/master/src/realflight_modules/px4ctrl/src/PX4CtrlFSM.cpp)

已配置并验证自动起降时，可在工作空间根目录执行 `bash shfiles/takeoff.sh` 和 `bash shfiles/land.sh`。
