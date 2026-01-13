# 故障排除指南

## 快速诊断

在运行GUI之前，先运行诊断脚本：

```bash
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 check_environment.py
```

这将检查所有依赖和环境，并提供具体的修复建议。

---

## 常见问题

### 问题1：PyQt5 导入错误

**错误信息**:
```
ImportError: cannot import name 'RosGraphException' from 'rosgraph'
或
ModuleNotFoundError: No module named 'PyQt5'
```

**原因**: PyQt5 未正确安装或导入路径有问题

**解决方案**:
```bash
# 方案1：使用pip安装
pip3 install --upgrade PyQt5

# 方案2：使用系统包管理器
sudo apt-get install python3-pyqt5

# 方案3：强制重新安装
pip3 install --force-reinstall PyQt5

# 验证安装
python3 -c "from PyQt5.QtWidgets import QApplication; print('✓ PyQt5 可用')"
```

---

### 问题2：获取话题列表失败

**错误信息**:
```
获取话题列表失败: too many values to unpack (expected 2)
```

**原因**: 
1. ROS Master 未运行
2. 跟踪节点未启动
3. 话题列表格式不匹配

**解决方案**:

**步骤1：检查ROS Master**
```bash
# 在新终端检查roscore是否运行
ps aux | grep roscore

# 如果未运行，启动它
roscore
```

**步骤2：检查跟踪节点**
```bash
# 在另一个新终端启动跟踪节点
cd ~/catkin_ws_dyn
source devel/setup.bash
python3 src/gazebo_playground/scripts/dynamic_object_tracker.py
```

**步骤3：检查话题**
```bash
# 验证话题是否发布
rostopic list

# 检查特定话题频率
rostopic hz /dynamic_sphere/pose_py
```

**步骤4：重试GUI**
```bash
python3 trajectory_manager_advanced.py
```

---

### 问题3：话题显示为橙色（不活跃）

**原因**: 
- 话题无数据或发布频率过低（< 0.1 Hz）
- 跟踪节点可能没有正确运行

**解决方案**:
```bash
# 检查话题是否有数据
rostopic echo -n 1 /dynamic_sphere/pose_py

# 如果无输出，说明话题无数据

# 检查跟踪节点日志
# 在跟踪节点所在终端查看错误信息
```

---

### 问题4：无法录制数据

**错误信息**:
```
rosbag: command not found
或
Error writing to bag: Permission denied
```

**解决方案**:

**方案1：重新安装rosbag**
```bash
sudo apt-get install --reinstall ros-noetic-rosbag
```

**方案2：修复权限**
```bash
mkdir -p ~/rosbag_recordings
chmod 755 ~/rosbag_recordings
```

**方案3：验证rosbag**
```bash
which rosbag
rosbag info --help
```

---

### 问题5：转换TUM格式失败

**错误信息**:
```
evo_traj: error processing bag file
```

**解决方案**:

**步骤1：验证bag文件**
```bash
rosbag info your_file.bag
```

**步骤2：检查话题是否在bag中**
```bash
rosbag info your_file.bag | grep "topics:"
```

**步骤3：手动测试evo**
```bash
evo_traj bag your_file.bag /dynamic_sphere/pose_py --save_as_tum
```

**步骤4：重新安装evo**
```bash
pip3 install --upgrade --force-reinstall evo
```

---

### 问题6：图表未显示

**原因**: matplotlib 后端配置问题

**解决方案**:
```bash
# 设置matplotlib后端
export MPLBACKEND=TkAgg

# 或写入 ~/.bashrc
echo "export MPLBACKEND=TkAgg" >> ~/.bashrc
source ~/.bashrc

# 再运行GUI
python3 trajectory_manager_advanced.py
```

---

### 问题7：GUI 窗口无法显示

**原因**: X11 或显示环境问题

**解决方案**:
```bash
# 检查DISPLAY
echo $DISPLAY

# 如果为空，设置它
export DISPLAY=:0

# 验证GUI库
python3 -c "from PyQt5.QtGui import QGuiApplication; print('✓ GUI库可用')"

# 尝试运行一个简单的PyQt5应用
python3 << 'EOF'
from PyQt5.QtWidgets import QApplication, QLabel
import sys
app = QApplication(sys.argv)
label = QLabel('Test')
label.show()
sys.exit(app.exec_())
EOF
```

---

## 完整启动流程

按顺序在不同的终端中运行：

### 终端1：启动仿真环境
```bash
source ~/catkin_ws_dyn/devel/setup.bash
~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh
```

### 终端2：启动跟踪节点
```bash
cd ~/catkin_ws_dyn
source devel/setup.bash
python3 src/gazebo_playground/scripts/dynamic_object_tracker.py

# 应该看到类似输出：
# [INFO] Python版动态物体跟踪节点已启动
# [INFO] 跟踪人模型: person1_0.5_0.5_1.8
# [INFO] 跟踪小球模型: dynamic_sphere
```

### 终端3：运行诊断脚本
```bash
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 check_environment.py

# 应该看到所有检查通过
```

### 终端3（继续）：启动GUI
```bash
python3 trajectory_manager_advanced.py
```

---

## 环境检查清单

在启动GUI前，检查以下各项：

### 系统环境
- [ ] Python 3.6+ 已安装
- [ ] ROS Noetic 已安装
- [ ] 工作空间 `~/catkin_ws_dyn` 存在
- [ ] 脚本目录 `~/catkin_ws_dyn/src/gazebo_playground/scripts` 存在

### ROS环境
- [ ] `echo $ROS_DISTRO` 显示 "noetic"
- [ ] `roscore` 正在运行或能够启动
- [ ] `rostopic list` 能返回话题列表

### Python依赖
- [ ] PyQt5：`python3 -c "import PyQt5; print(PyQt5.__version__)"`
- [ ] rospy：`python3 -c "import rospy; print('OK')"`
- [ ] rosbag：`python3 -c "import rosbag; print('OK')"`
- [ ] evo：`evo_traj --version` 显示版本号

### 话题数据
- [ ] Gazebo 仿真正在运行
- [ ] 跟踪节点已启动
- [ ] `rostopic list` 显示至少5个话题
- [ ] 话题有数据：`rostopic echo -n 1 /dynamic_sphere/pose_py`

---

## 获取帮助

如果以上步骤都无法解决问题，请：

1. **收集诊断信息**:
```bash
python3 check_environment.py > ~/diagnosis.txt 2>&1
cat ~/diagnosis.txt
```

2. **检查日志**:
```bash
# ROS日志
cat ~/.ros/log/latest/*.log

# 系统日志
dmesg | tail -20
journalctl -xe | tail -30
```

3. **运行详细诊断**:
```bash
# 详细的Python环境信息
python3 -m pip list

# ROS信息
rospack list | head -20
rostopic list
rosservice list
```

4. **报告问题**:
提供以下信息：
- `diagnosis.txt` 输出
- GUI 错误消息（完整的错误堆栈）
- 系统版本：`uname -a`
- ROS 版本：`rosversion -d`
- Python 版本：`python3 --version`

---

## 高级调试

### 启用详细日志
```bash
# ROS调试
export ROSCONSOLE_FORMAT='[${severity}] [${node}] [${time}]: ${message}'
export ROSCONSOLE_DEFAULT_LEVEL=DEBUG

# 运行跟踪节点
python3 dynamic_object_tracker.py
```

### Python调试
```bash
# 在代码中添加调试信息
python3 -m pdb trajectory_manager_advanced.py
```

### 网络诊断
```bash
# 检查ROS通信
roswtf

# 检查节点连接
rosnode list
rosnode info /node_name
```

---

**最后更新**: 2025-01-05
**适用版本**: trajectory_manager_advanced.py v1.0





