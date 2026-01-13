# 启动指南

## 🚀 快速启动（推荐）

### 方案1：完整自动启动（最简单）

```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

这个脚本会自动：
- ✓ 检查ROS环境
- ✓ 检测或启动roscore
- ✓ 安装缺失的Python依赖
- ✓ 启动GUI应用

**适用场景**：第一次使用或不确定环境是否配置正确

---

### 方案2：手动启动（需要知道什么在运行）

这种方式需要在不同的终端中分别启动各个组件。

#### 终端1：启动仿真环境
```bash
source ~/catkin_ws_dyn/devel/setup.bash
~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh
```

#### 终端2：启动ROS Master
```bash
roscore
```

#### 终端3：启动跟踪节点
```bash
cd ~/catkin_ws_dyn
source devel/setup.bash
python3 src/gazebo_playground/scripts/dynamic_object_tracker.py
```

#### 终端4：启动GUI
```bash
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 trajectory_manager_advanced.py
```

**适用场景**：调试或对各个组件有特殊需求

---

### 方案3：简化启动（假设roscore已在运行）

```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/run_gui_simple.sh
```

这个脚本会：
- ✓ 检查roscore是否运行
- ✓ 直接启动GUI（不启动roscore）

**适用场景**：roscore已经在后台运行

---

## 🔍 诊断

### 运行环境诊断

在启动GUI前，运行诊断脚本检查所有依赖：

```bash
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/check_environment.py
```

输出示例：
```
============================================================
  Python 环境
============================================================
Python 版本: 3.8.10 ...
Python 可执行文件: /usr/bin/python3

============================================================
  PyQt5 检查
============================================================
✓ PyQt5 已安装
  版本: 5.14.1
  ...

... 更多检查项 ...

============================================================
诊断总结
============================================================

检查结果: 8/8 通过

  ✓ 通过: python
  ✓ 通过: pyqt5
  ✓ 通过: evo
  ✓ 通过: rospy
  ✓ 通过: ros_env
  ✓ 通过: ros_master
  ✓ 通过: rosbag
  ✓ 通过: workspace
  ✓ 通过: topics

============================================================
✓ 所有检查通过！
============================================================

现在可以启动GUI:
  cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
  python3 trajectory_manager_advanced.py

或使用启动脚本:
  ./start_gui.sh
```

---

## 📋 启动脚本列表

| 脚本 | 功能 | 何时使用 |
|------|------|--------|
| `start_gui.sh` | 完整启动（包含环境检查和依赖安装） | 第一次使用或完整启动 |
| `run_gui_simple.sh` | 简化启动（只启动GUI） | roscore已运行 |
| `check_environment.py` | 环境诊断 | 故障排除 |

---

## 🛠️ 环境设置

### 首次使用的完整步骤

**步骤1：检查环境**
```bash
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/check_environment.py
```

**步骤2：如果诊断通过**
```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

**步骤3：如果诊断失败**

查看 `TROUBLESHOOTING.md` 获取解决方案，或手动执行：
```bash
# 安装依赖
bash ~/catkin_ws_dyn/src/gazebo_playground/scripts/install_dependencies.sh

# 再次诊断
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/check_environment.py
```

---

## 🎯 常见启动场景

### 场景1：全新安装，第一次运行

```bash
# 1. 安装所有依赖
bash ~/catkin_ws_dyn/src/gazebo_playground/scripts/install_dependencies.sh

# 2. 检查环境
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/check_environment.py

# 3. 启动GUI
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

### 场景2：环境已配置，日常使用

```bash
# 直接启动
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

### 场景3：已有运行的roscore，只想启动GUI

```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/run_gui_simple.sh
```

### 场景4：需要在不同的计算机上启动

```bash
# 在需要的计算机上：
1. 确保安装了ROS Noetic
2. 在工作空间中编译
3. 运行诊断脚本
4. 使用start_gui.sh启动
```

---

## ⚙️ 环境变量

### 推荐的环境配置

在 `~/.bashrc` 中添加：

```bash
# ROS环境
source /opt/ros/noetic/setup.bash
source ~/catkin_ws_dyn/devel/setup.bash

# GUI显示设置
export DISPLAY=:0
export MPLBACKEND=TkAgg

# ROS配置
export ROS_MASTER_URI=http://localhost:11311
export ROS_HOSTNAME=localhost
```

然后重新加载：
```bash
source ~/.bashrc
```

---

## 🔒 端口和进程检查

### 检查roscore是否运行

```bash
# 方法1：检查进程
ps aux | grep roscore

# 方法2：检查端口
netstat -an | grep 11311

# 方法3：使用rostopic
rostopic list
```

### 清理进程

```bash
# 杀死所有ROS进程
killall roscore
killall python
killall gzserver
killall gzclient

# 或更激进的方法
pkill -f ros
```

### 清理日志

```bash
# ROS日志超过1GB时执行
rosclean purge
```

---

## 📊 性能优化建议

### 第一次启动

- 在SSD上运行（如果可能）
- 关闭其他大型应用
- 确保足够的内存（至少8GB）

### 日常使用

- 定期清理ROS日志：`rosclean purge`
- 定期清理bag文件：`rm ~/rosbag_recordings/*.bag`
- 监控磁盘空间：`df -h`

### 远程连接

```bash
# 如果通过SSH连接，需要设置X11转发
ssh -X user@remote_host

# 然后设置显示
export DISPLAY=localhost:10.0
```

---

## 🆘 快速故障排除

### GUI无法启动

```bash
# 1. 检查环境
python3 check_environment.py

# 2. 检查PyQt5
python3 -c "from PyQt5.QtWidgets import QApplication; print('✓')"

# 3. 重新安装PyQt5
pip3 install --force-reinstall PyQt5
```

### 无法连接ROS Master

```bash
# 1. 检查roscore是否运行
ps aux | grep roscore

# 2. 如果未运行，启动它
roscore

# 3. 验证连接
rostopic list
```

### 话题无数据

```bash
# 1. 检查跟踪节点是否运行
ps aux | grep dynamic_object_tracker

# 2. 启动跟踪节点
cd ~/catkin_ws_dyn
source devel/setup.bash
python3 src/gazebo_playground/scripts/dynamic_object_tracker.py

# 3. 检查话题
rostopic list
rostopic echo -n 1 /dynamic_sphere/pose_py
```

---

## 📝 启动脚本调试

### 查看启动脚本输出

```bash
# 直接运行（查看所有输出）
bash -x ~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh

# 或重定向到文件
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh 2>&1 | tee ~/gui_startup.log
```

### 逐行执行

```bash
# 加载环境
source /opt/ros/noetic/setup.bash
source ~/catkin_ws_dyn/devel/setup.bash

# 检查ROS
echo $ROS_DISTRO
roscore &

# 启动GUI
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 trajectory_manager_advanced.py
```

---

## 📚 相关文档

- **快速开始**: `QUICK_START.md`
- **详细说明**: `GUI_README.md`
- **故障排除**: `TROUBLESHOOTING.md`
- **安装指南**: `INSTALLATION_GUIDE.md`
- **项目总览**: `PROJECT_OVERVIEW.md`

---

## 💡 提示

1. **第一次运行时，请使用 `start_gui.sh`** - 它会自动处理所有问题
2. **如果遇到问题，先运行 `check_environment.py`** - 它会准确告诉您缺什么
3. **定期清理日志和bag文件** - 防止磁盘空间满
4. **在 `~/.bashrc` 中配置ROS环境** - 省去每次都source的麻烦

---

**最后更新**: 2025-01-05
**适用版本**: v1.0





