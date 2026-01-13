# 完整安装指南

## 📋 目录

1. [系统要求](#系统要求)
2. [前置准备](#前置准备)
3. [自动安装](#自动安装)
4. [手动安装](#手动安装)
5. [验证安装](#验证安装)
6. [首次使用](#首次使用)
7. [故障排除](#故障排除)

## 🖥️ 系统要求

### 操作系统
- **推荐**: Ubuntu 20.04 LTS 或更高版本
- **验证**: Ubuntu 20.04, 22.04

### 硬件要求
- **CPU**: 多核处理器（建议4核以上）
- **内存**: 8GB 以上（处理大数据集需要16GB+）
- **磁盘**: 
  - 安装文件: ~2GB
  - 临时数据: 根据录制时长，通常5-50GB
- **网络**: 网络连接（用于下载依赖）

### ROS环境
```bash
# 检查ROS安装
ros --version
# 预期输出: ROS Noetic Ninjemys

# 检查ROS工作空间
echo $ROS_PACKAGE_PATH
```

## 🚀 前置准备

### 1. 更新系统包
```bash
sudo apt-get update
sudo apt-get upgrade -y
```

### 2. 确保ROS已安装
```bash
# 如果未安装ROS Noetic
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt-get update
sudo apt-get install ros-noetic-desktop-full -y
```

### 3. 加载ROS环境
```bash
source /opt/ros/noetic/setup.bash

# 建议添加到 ~/.bashrc 以便每次登录自动加载
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
```

### 4. 验证工作空间
```bash
# 导航到工作空间
cd ~/catkin_ws_dyn

# 验证结构
ls -la src/gazebo_playground/scripts/
```

## 🔧 自动安装（推荐）

### 方式1：使用安装脚本（最简单）

```bash
# 1. 导航到脚本目录
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts

# 2. 运行安装脚本
bash install_dependencies.sh

# 脚本会自动：
# - 检查Python版本
# - 验证ROS环装
# - 安装系统依赖
# - 安装Python包
# - 验证安装结果
```

**预期输出：**
```
==========================================
ROS轨迹管理工具 - 依赖安装脚本
==========================================

[1/5] 检查Python版本...
Python 3.8.10
✓ 使用Python 3.8

[2/5] 检查ROS环境...
✓ ROS已安装

[3/5] 安装系统依赖...
✓ 系统依赖已满足

[4/5] 安装Python包...
  安装 PyQt5>=5.15.0...
  ✓ PyQt5 OK
  安装 evo>=1.12.0...
  ✓ evo_traj OK
  ...

[5/5] 验证安装...
  ✓ PyQt5 OK
  ✓ evo_traj OK
  ✓ rosbag OK

==========================================
✓ 所有依赖安装成功！
==========================================

现在可以启动GUI：
  cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
  python3 trajectory_manager_advanced.py
```

### 方式2：使用启动脚本

```bash
# 1. 使启动脚本可执行（第一次只需做一次）
chmod +x ~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh

# 2. 运行启动脚本
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh

# 脚本会自动：
# - 检查ROS环境
# - 安装缺失的包
# - 启动GUI
```

## 📦 手动安装

如果自动脚本失败，可以手动安装。

### 步骤1：安装系统依赖

```bash
# 更新包列表
sudo apt-get update

# 安装Qt5库
sudo apt-get install -y \
    libqt5gui5 \
    libqt5core5a \
    python3-pyqt5 \
    python3-pyqt5.qtcore \
    python3-pyqt5.qtgui

# 安装ROS工具
sudo apt-get install -y \
    ros-noetic-rosbag \
    ros-noetic-rosbag-storage \
    python3-rosbag
```

### 步骤2：安装Python包

```bash
# 升级pip
pip3 install --upgrade pip

# 安装PyQt5
pip3 install PyQt5>=5.15.0

# 安装evo
pip3 install evo>=1.12.0

# 安装其他依赖
pip3 install numpy scipy matplotlib
```

### 步骤3：验证各组件

```bash
# 验证Python版本
python3 --version

# 验证PyQt5
python3 -c "import PyQt5; print('PyQt5 version:', PyQt5.__version__)"

# 验证evo
which evo_traj
evo_traj --version

# 验证rosbag
python3 -c "import rosbag; print('rosbag available')"

# 验证ROS
roscore --help
```

## ✅ 验证安装

### 完整验证检查表

```bash
#!/bin/bash
echo "=== 安装验证 ==="
echo ""

# 1. Python版本
echo "[1] Python 版本"
python3 --version
echo ""

# 2. PyQt5
echo "[2] PyQt5"
python3 -c "from PyQt5.QtWidgets import QApplication; print('✓ PyQt5导入成功')" && echo "✓ PyQt5 可用" || echo "✗ PyQt5 失败"
echo ""

# 3. evo_traj
echo "[3] evo_traj"
which evo_traj && echo "✓ evo_traj 可执行" || echo "✗ evo_traj 未找到"
evo_traj --version
echo ""

# 4. rosbag
echo "[4] rosbag"
python3 -c "import rosbag; print('✓ rosbag 导入成功')" && echo "✓ rosbag 可用" || echo "✗ rosbag 失败"
echo ""

# 5. ROS环境
echo "[5] ROS 环境"
echo "ROS_DISTRO: $ROS_DISTRO"
echo "ROS_MASTER_URI: $ROS_MASTER_URI"
echo ""

# 6. GUI脚本
echo "[6] GUI 脚本文件"
ls -l ~/catkin_ws_dyn/src/gazebo_playground/scripts/trajectory_manager_*.py
echo ""

echo "=== 验证完成 ==="
```

运行验证：
```bash
# 保存上面的脚本为 verify_installation.sh
chmod +x verify_installation.sh
./verify_installation.sh
```

## 🎯 首次使用

### 启动顺序

**终端1 - 启动仿真环境：**
```bash
# 加载环境
source ~/catkin_ws_dyn/devel/setup.bash

# 启动仿真（根据您的配置）
~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh
```

**终端2 - 启动跟踪节点：**
```bash
# 加载环境
source ~/catkin_ws_dyn/devel/setup.bash

# 启动跟踪节点
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/dynamic_object_tracker.py
```

**终端3 - 启动GUI：**
```bash
# 加载环境
source ~/catkin_ws_dyn/devel/setup.bash

# 启动GUI
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 trajectory_manager_advanced.py
```

### 首次运行检查表

- [ ] Gazebo窗口已打开
- [ ] 仿真对象可见
- [ ] 在终端2中看到"追踪节点已启动"
- [ ] GUI窗口正常显示
- [ ] 话题监控标签页可以显示话题列表
- [ ] 点击"立即检测"后看到绿色状态

## 🐛 故障排除

### 问题1：GUI无法启动

**症状**: 
```
ModuleNotFoundError: No module named 'PyQt5'
```

**解决方案**:
```bash
# 重新安装PyQt5
pip3 install --upgrade --force-reinstall PyQt5

# 或使用apt
sudo apt-get install -y python3-pyqt5
```

### 问题2：evo_traj命令未找到

**症状**:
```
-bash: evo_traj: command not found
```

**解决方案**:
```bash
# 检查evo是否正确安装
python3 -c "from evo.tools import evo_traj" 

# 重新安装evo
pip3 install --upgrade --force-reinstall evo

# 或手动指定路径
python3 -m evo.tools.evo_traj
```

### 问题3：ROS通信失败

**症状**:
```
ERROR: Could not contact rosmaster
```

**解决方案**:
```bash
# 检查ROS Master是否运行
ps aux | grep rosmaster

# 如果未运行，手动启动
roscore &
```

### 问题4：话题无法检测

**症状**:
```
没有话题显示或都是橙色（不活跃）
```

**解决方案**:
1. 确保跟踪节点正在运行
2. 检查话题发布：`rostopic list`
3. 检查特定话题的频率：`rostopic hz /topic_name`
4. 检查ROS Master连接

### 问题5：rosbag录制失败

**症状**:
```
rosbag: command not found
或
Error writing to bag: Permission denied
```

**解决方案**:
```bash
# 重新安装rosbag
sudo apt-get install --reinstall ros-noetic-rosbag

# 检查权限
ls -la ~/rosbag_recordings/

# 如果文件夹不可写，修复权限
mkdir -p ~/rosbag_recordings
chmod 755 ~/rosbag_recordings
```

### 问题6：转换TUM格式失败

**症状**:
```
evo_traj: error processing bag file
```

**解决方案**:
```bash
# 验证bag文件有效性
rosbag info your_file.bag

# 检查话题是否在bag中
rosbag info your_file.bag | grep "topics:"

# 手动测试evo_traj
evo_traj bag your_file.bag /dynamic_sphere/pose_py --save_as_tum
```

### 问题7：图表未显示

**症状**:
```
分析后无图表弹出
```

**解决方案**:
```bash
# 设置matplotlib后端
export MPLBACKEND=TkAgg

# 或在代码中设置
export DISPLAY=:0  # 如果在远程环境
```

## 📊 常见配置问题

### 无法找到Python3

```bash
# 检查Python位置
which python3
which python

# 如果缺失，安装Python3
sudo apt-get install python3 python3-pip
```

### 权限不足

```bash
# 不使用sudo，改为
pip install --user PyQt5

# 如果需要系统级安装
sudo pip3 install PyQt5
```

### 网络问题导致下载失败

```bash
# 使用清华镜像
pip install -i https://mirrors.tuna.tsinghua.edu.cn/pypi/web/simple PyQt5

# 或使用阿里镜像
pip install -i http://mirrors.aliyun.com/pypi/simple PyQt5
```

## 📝 安装日志

安装过程会生成日志，保存位置：
```bash
~/.pip/pip.log
~/.cache/pip/http-cache/
```

查看安装日志：
```bash
pip install --verbose PyQt5
```

## 🔍 高级诊断

### 检查完整系统状态

```bash
# 所有依赖版本
pip show PyQt5 evo numpy scipy matplotlib

# ROS信息
ros_version
rospack list

# Python环境
python3 -m pip list

# 系统信息
uname -a
lsb_release -a
```

### 创建诊断报告

```bash
#!/bin/bash
# diagnostic_report.sh
cat << EOF > ~/autofly_diagnostic.txt
=== AutoFly 诊断报告 ===
时间: $(date)

系统信息:
$(uname -a)

Python: $(python3 --version)
PyQt5: $(python3 -c "import PyQt5; print(PyQt5.__version__)" 2>/dev/null)
evo: $(evo_traj --version 2>/dev/null)
ROS: $(echo $ROS_DISTRO)

ROS工作空间:
$(ls -la ~/catkin_ws_dyn/src/gazebo_playground/scripts/)

网络连接:
$(ping -c 1 google.com 2>/dev/null && echo "OK" || echo "FAIL")

磁盘空间:
$(df -h ~ | tail -1)
EOF

cat ~/autofly_diagnostic.txt
```

## 📞 获取帮助

如果遇到问题：

1. **查看文档**：
   - `QUICK_START.md` - 快速开始
   - `GUI_README.md` - 详细说明
   - `PROJECT_OVERVIEW.md` - 系统设计

2. **检查日志**：
   ```bash
   dmesg | tail -20
   journalctl -xe
   ```

3. **ROS社区**：
   - https://discourse.ros.org/
   - ROS Q&A: https://answers.ros.org/

4. **AutoFly团队**：
   - 提交Issue
   - 联系维护者

---

**文档版本**: v1.0
**最后更新**: 2025-01-05
**验证环境**: Ubuntu 20.04, ROS Noetic
