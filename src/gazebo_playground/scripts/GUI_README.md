# ROS轨迹录制分析管理工具

## 概述

这是一个为ROS动态物体跟踪仿真设计的GUI工具集合，用于简化以下工作流程：
- ROS话题实时监控和健康检测
- rosbag录制管理
- evo_traj轨迹转换和分析

## 功能特性

### 🔍 话题监控（Topic Monitor）
- **实时健康检测**：显示每个话题的发布频率和状态
- **可靠性判断**：自动判断话题是否活跃（频率 > 0.1 Hz）
- **快速选择**：支持全选、仅选活跃话题、全不选
- **颜色编码**：绿色=活跃，橙色=不活跃

### 📝 录制管理（Recording Management）
- **一键启动/停止录制**：无需手动运行rosbag命令
- **实时统计**：显示录制时长和文件大小
- **文件列表**：自动列出已录制的bag文件
- **灵活配置**：自定义输出路径和文件前缀

### 📈 轨迹分析（Trajectory Analysis）
- **TUM格式转换**：自动使用evo_traj转换轨迹
- **参考轨迹选择**：灵活选择对齐基准
- **批量对比**：支持多条轨迹同时对比分析
- **可视化绘制**：生成XYZ平面图表

## 安装

### 前置要求
```bash
# 基础ROS包
sudo apt-get install ros-noetic-rosbag

# Python包
pip install PyQt5 evo
```

### 快速启动
```bash
# 方式1：使用启动脚本
chmod +x ~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh

# 方式2：直接运行（推荐高级版本）
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 trajectory_manager_advanced.py
```

## 使用指南

### 步骤1：监控话题健康状态
1. 启动GUI应用
2. 进入"📊 话题监控"标签页
3. 点击"立即检测"按钮检测所有话题
4. 观察发布频率和状态
5. 选择要录制的话题：
   - 点击"仅选活跃"自动选择有数据的话题
   - 或手动勾选特定话题

### 步骤2：录制ROS话题
1. 进入"📝 录制管理"标签页
2. 配置输出路径（默认: `~/rosbag_recordings`）
3. 设置文件名前缀（可选）
4. 点击"▶ 开始录制"启动录制
5. 实时查看：
   - 录制时长（HH:MM:SS格式）
   - 文件大小（MB）
6. 点击"■ 停止录制"结束录制

### 步骤3：分析轨迹数据
1. 进入"📈 轨迹分析"标签页
2. 选择bag文件（从录制管理中自动列出）
3. 选择参考轨迹（默认：/dynamic_person/pose_py）
4. 选择要比较的轨迹
5. **转换为TUM格式**：
   - 点击"转换为TUM格式"按钮
   - 等待转换完成
6. **开始分析**：
   - 配置分析选项（对齐、完整检查、绘制图表）
   - 点击"开始分析"按钮
   - 弹出结果窗口显示对比结果

## 与原命令行的对应关系

### 原来的工作流程
```bash
# 1. 启动仿真
source ~/catkin_ws_dyn/devel/setup.bash
~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh

# 2. 在新终端启动跟踪节点
python3 dynamic_object_tracker.py

# 3. 在新终端录制话题
rosbag record -O recording_20250105.bag \
  /dynamic_sphere/pose_py \
  /obj_states_pose \
  /ball_tracking_pose \
  /dynamic_person/pose_py \
  /dynamic_obstacles/pose_py

# 4. 停止录制 (Ctrl+C)

# 5. 转换为TUM格式
evo_traj bag recording_20250105.bag \
  /dynamic_sphere/pose_py \
  /obj_states_pose \
  /dynamic_person/pose_py \
  /dynamic_obstacles/pose_py \
  --save_as_tum

# 6. 分析数据
evo_traj bag recording_20250105.bag \
  /dynamic_sphere/pose_py \
  /obj_states_pose \
  /dynamic_person/pose_py \
  /dynamic_obstacles/pose_py \
  -a --ref /dynamic_person/pose_py \
  -v --full_check --plot --plot_mode xyz
```

### 使用GUI的简化工作流程
1. 启动GUI应用
2. 在话题监控中选择要录制的话题
3. 在录制管理中点击"开始录制"
4. 在轨迹分析中选择bag文件
5. 点击"开始分析"

## 高级用法

### 话题健康检查原理
- 每2秒自动检测一次所有话题
- 使用`rostopic hz`获取发布频率
- 频率 > 0.1 Hz 判定为活跃
- 灰色表示检测中，绿色表示活跃，橙色表示不活跃

### 录制统计显示
- **录制时长**：实时显示已录制时长
- **文件大小**：实时显示bag文件大小
- 帮助判断是否录制足够数据

### 轨迹分析选项
- **对齐轨迹**：使用evo_traj的对齐功能
- **完整检查**：进行完整的轨迹检查
- **绘制图表**：在XYZ三个维度绘制对比图

## 常见问题

### Q1：为什么某些话题显示为"不活跃"？
**A：** 可能原因：
- 话题发布节点未启动
- 话题发布频率过低（< 0.1 Hz）
- ROS通信出现问题

**解决方案：**
- 检查所有必要的ROS节点是否已启动
- 在终端运行`rostopic list`查看所有话题
- 运行`rostopic hz /topic_name`检查特定话题频率

### Q2：为什么无法启动录制？
**A：** 可能原因：
- 未选择任何话题
- rosbag命令不可用
- 输出路径不可写

**解决方案：**
- 确保在话题监控中选择了至少一个话题
- 检查rosbag是否已安装：`which rosbag`
- 确保输出路径有写权限

### Q3：转换TUM格式失败？
**A：** 可能原因：
- evo_traj未安装
- bag文件不存在或损坏
- 话题不在bag文件中

**解决方案：**
- 安装evo：`pip install evo`
- 验证bag文件：`rosbag info your_file.bag`
- 检查选中的话题是否在bag文件中

### Q4：分析结果窗口未显示？
**A：** 可能原因：
- matplotlib后端配置问题
- 话题时间序列不对齐

**解决方案：**
- 设置matplotlib后端：`export MPLBACKEND=Agg`
- 在分析前确保所有话题有充足数据

## 文件说明

```
scripts/
├── trajectory_manager_gui.py          # 基础版本
├── trajectory_manager_advanced.py     # 高级版本（推荐）
├── start_gui.sh                       # 启动脚本
├── dynamic_object_tracker.py          # 原始跟踪节点
└── GUI_README.md                      # 本文件
```

## 版本对比

| 功能 | 基础版 | 高级版 |
|------|--------|--------|
| 话题选择 | ✓ | ✓ |
| 基础监控 | ✓ | ✓ |
| 频率检测 | ✗ | ✓ |
| 活跃判定 | ✗ | ✓ |
| 录制统计 | ✓ | ✓ |
| 时长显示 | ✗ | ✓ |
| 分析选项 | 基础 | 完整 |

## 调试技巧

### 在终端查看日志
```bash
# 运行时检查ROS错误
rostopic list
rostopic hz /topic_name
rostopic type /topic_name

# 检查bag文件信息
rosbag info your_file.bag

# 手动测试evo_traj
evo_traj bag your_file.bag /topic1 /topic2 --save_as_tum
```

### 环境变量配置
```bash
# 如果图表不显示，设置matplotlib后端
export MPLBACKEND=TkAgg

# 增加调试输出
export ROSCONSOLE_FORMAT='[${severity}] [${node}]: ${message}'
```

## 依赖包版本要求

```
PyQt5>=5.15.0
evo>=1.12.0
rosbag (ROS Noetic)
rospy (ROS Noetic)
```

## 许可证

此代码遵循与catkin_ws_dyn相同的许可证。

## 联系与支持

如有问题或建议，请提交issue或联系开发团队。

---

**最后更新**: 2025-01-05
**作者**: AutoFly Team
