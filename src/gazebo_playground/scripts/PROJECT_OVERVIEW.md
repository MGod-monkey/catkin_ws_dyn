# ROS轨迹管理系统 - 项目总览

## 📋 项目概述

本项目为AutoFly动态物体追踪仿真平台提供了一套完整的数据采集、录制、转换和分析工具集。通过PyQt5 GUI应用，用户可以轻松管理复杂的ROS话题监控、rosbag录制和evo_traj轨迹分析工作流程。

### 核心问题与解决方案

| 问题 | 原始方案 | GUI方案 |
|------|--------|--------|
| 话题可靠性未知 | 手动检查 | 自动健康检测 |
| 录制命令繁琐 | 记忆复杂的rosbag命令 | 一键录制 |
| 频率不一致 | 手动处理 | 自动处理 |
| 分析步骤多 | 运行多个命令 | 集成一体 |
| 难以追踪进度 | 无可视化反馈 | 实时统计显示 |

## 🏗️ 系统架构

```
┌─────────────────────────────────────────────────────────┐
│        ROS Trajectory Management GUI System             │
├─────────────────────────────────────────────────────────┤
│                                                           │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐  │
│  │   Topic      │  │  Recording   │  │  Trajectory  │  │
│  │   Monitor    │  │  Management  │  │  Analysis    │  │
│  └──────────────┘  └──────────────┘  └──────────────┘  │
│         ↓                ↓                    ↓          │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐  │
│  │  rostopic    │  │   rosbag     │  │   evo_traj   │  │
│  │    hz        │  │   record     │  │    bag       │  │
│  └──────────────┘  └──────────────┘  └──────────────┘  │
│         ↓                ↓                    ↓          │
│  ┌─────────────────────────────────────────────────────┐│
│  │              ROS Master & Topics                    ││
│  └─────────────────────────────────────────────────────┘│
│                                                           │
└─────────────────────────────────────────────────────────┘
```

## 📁 文件结构

```
src/gazebo_playground/scripts/
├── trajectory_manager_gui.py              # 基础版本
│   ├── 基础话题选择
│   ├── 简单录制管理
│   └── 基本分析功能
│
├── trajectory_manager_advanced.py         # 高级版本（推荐）
│   ├── TopicHealthMonitor                # 话题健康监控线程
│   ├── EnhancedTopicSelectorWidget        # 增强的话题选择
│   ├── EnhancedRecordingWidget            # 增强的录制管理
│   ├── EnhancedAnalysisWidget             # 增强的分析工具
│   └── TrajectoryManagerAdvancedGUI       # 主窗口
│
├── dynamic_object_tracker.py              # 核心跟踪节点
│   ├── 订阅gazebo模型状态
│   ├── 发布多个话题
│   └── 数据同步管理
│
├── start_gui.sh                           # 启动脚本
│   ├── 环境检查
│   ├── 依赖验证
│   └── GUI启动
│
├── install_dependencies.sh                # 依赖安装脚本
│   ├── 检查系统环境
│   ├── 安装依赖包
│   └── 验证安装结果
│
├── QUICK_START.md                         # 快速开始指南
├── GUI_README.md                          # 详细文档
└── PROJECT_OVERVIEW.md                    # 本文件
```

## 🔄 工作流程

### 完整数据采集流程

```
启动仿真环境
    ↓
启动跟踪节点 (dynamic_object_tracker.py)
    ↓
启动GUI应用
    ├─→ 话题监控 → 检测活跃话题 → 选择要录制的话题
    ├─→ 录制管理 → 开始录制 → 等待 → 停止录制 → bag文件
    └─→ 轨迹分析 → 选择bag文件 → 转换TUM → 分析对比
    ↓
输出结果
    ├─ TUM格式轨迹文件
    ├─ 可视化图表
    └─ 分析报告
```

## 🎯 核心功能模块

### 1. 话题健康监控 (TopicHealthMonitor)

**职责**：实时检测ROS话题状态

**工作原理**：
```python
每2秒循环：
  获取所有话题列表 → 对每个话题：
    使用 `rostopic hz` 获取发布频率
    判断：频率 > 0.1 Hz → 活跃(绿)；否则不活跃(橙)
    更新UI显示
```

**输出信息**：
- 话题名称
- 消息类型
- 发布频率（Hz）
- 状态（活跃/不活跃）
- 颜色编码

### 2. 录制管理 (EnhancedRecordingWidget)

**职责**：简化rosbag的录制过程

**工作原理**：
```python
启动录制时：
  1. 验证选中话题非空
  2. 创建输出目录
  3. 生成带时间戳的文件名
  4. 执行 `rosbag record` 命令
  5. 启动计时器更新统计

停止录制时：
  1. 发送SIGTERM信号给rosbag进程
  2. 等待进程正常退出
  3. 刷新文件列表
  4. 显示最终统计
```

**实时统计**：
- 录制时长（HH:MM:SS）
- 文件大小（MB）
- 文件列表

### 3. 轨迹分析 (EnhancedAnalysisWidget)

**职责**：集成evo_traj进行轨迹对比分析

**支持的操作**：

#### 3.1 转换为TUM格式
```bash
evo_traj bag <file.bag> <topic1> <topic2> --save_as_tum
```

输出文件格式：
```
timestamp x y z qx qy qz qw
```

#### 3.2 轨迹对比分析
```bash
evo_traj bag <file.bag> <topics...> \
  -a                    # 对齐轨迹
  --ref <ref_topic>     # 参考轨迹
  --full_check          # 完整检查
  --plot                # 绘制图表
  --plot_mode xyz       # 3D模式
```

输出内容：
- ATE (Absolute Trajectory Error)
- RPE (Relative Pose Error)
- 可视化图表
- 统计数据

## 🔧 技术实现细节

### PyQt5 多线程架构

```
主线程 (GUI)
    ├─ UI响应
    ├─ 用户交互
    └─ 信号分发
         ↓
    工作线程 (TopicHealthMonitor)
         ├─ 后台话题检测
         ├─ 不阻塞GUI
         └─ 定期发送更新信号
```

### 信号-槽机制

```python
# 话题监控线程
TopicHealthMonitor.topic_health_updated.connect(
    EnhancedTopicSelectorWidget.update_topic_health
)

# 实时更新UI，无需轮询
```

### 进程管理

```python
# 启动rosbag
self.recording_process = subprocess.Popen(
    ['rosbag', 'record', '-O', bag_path] + topics
)

# 监控进程状态
self.recording_process.poll()

# 优雅关闭
self.recording_process.terminate()
self.recording_process.wait(timeout=5)
```

## 📊 数据流

### 话题数据流
```
Gazebo Simulation
    ├─ /gazebo/model_states
    ├─ /gazebo/link_states
    └─ [其他gazebo话题]
         ↓
Dynamic Object Tracker
    ├─ /dynamic_person/pose_py
    ├─ /dynamic_sphere/pose_py
    ├─ /obj_states_pose
    ├─ /ball_tracking_pose
    └─ /dynamic_obstacles/pose_py
         ↓
ROS Topic 
    ├─ GUI监控
    ├─ rosbag录制
    └─ 其他订阅者
         ↓
.bag 文件
    ├─ 压缩存储
    ├─ 时间同步
    └─ 支持回放
         ↓
evo_traj处理
    ├─ TUM格式转换
    ├─ 轨迹对齐
    └─ 分析对比
         ↓
结果输出
    ├─ .tum文件
    ├─ 图表文件
    └─ 分析报告
```

## ⚡ 性能优化

### 内存优化
- 使用线程处理后台任务
- 避免在主线程做重操作
- 及时释放资源

### 磁盘优化
- 只录制选中的话题
- 支持自定义输出路径
- bag文件自动压缩

### UI优化
- 异步更新显示
- 缓存话题信息
- 降低刷新频率

## 🐛 错误处理

### 异常捕获机制

```python
try:
    # 执行操作
except rospy.exceptions.ROSException:
    # ROS通信异常
except subprocess.TimeoutExpired:
    # 进程超时
except FileNotFoundError:
    # 文件不存在
except Exception as e:
    # 通用异常处理
```

### 用户反馈

所有异常都通过GUI对话框显示：
```python
QMessageBox.critical(self, "错误", f"详细信息: {str(e)}")
QMessageBox.warning(self, "警告", "说明性信息")
QMessageBox.information(self, "成功", "操作完成")
```

## 📈 扩展性设计

### 如何添加新话题类型

1. 在 `EnhancedAnalysisWidget.__init__` 中添加到下拉菜单
2. 话题监控会自动检测
3. 录制和分析自动支持

### 如何添加新分析功能

1. 在 `EnhancedAnalysisWidget` 中添加新方法
2. 连接到对应的按钮
3. 使用evo_traj API处理

### 如何添加新的输出格式

```python
def convert_to_kitti(self):
    cmd = ['evo_traj', 'bag', bag_file] + trajectories + ['--save_as_kitti']
    subprocess.run(cmd)
```

## 🔐 安全考虑

### 输入验证
- 检查文件存在性
- 验证话题名称
- 检查路径可写性

### 权限管理
- 不需要sudo权限
- 使用用户权限访问文件
- 仅在必要时提升权限

### 数据完整性
- 等待rosbag正常关闭
- 验证bag文件可读性
- 检查转换结果

## 📚 集成方案

### 与existing系统集成

```
┌─────────────────────────────────┐
│    AutoFly Simulation System     │
├─────────────────────────────────┤
│  Gazebo + PX4 Autopilot + IRIS  │
│         (已有系统)               │
└────────────────┬────────────────┘
                 ↓
┌─────────────────────────────────┐
│  Dynamic Object Tracker Node    │
│         (现有代码)               │
└────────────────┬────────────────┘
                 ↓
┌─────────────────────────────────┐
│   GUI Management Tools          │
│         (新增功能)               │
│  ✓ 话题监控                     │
│  ✓ 录制管理                     │
│  ✓ 轨迹分析                     │
└─────────────────────────────────┘
```

## 🚀 使用场景

### 场景1：系统标定
- 录制多组标准轨迹
- 对比不同算法的结果
- 计算ATE/RPE指标

### 场景2：性能评估
- 长时间运行测试
- 记录所有话题数据
- 离线分析系统表现

### 场景3：故障排查
- 快速录制问题发生时的数据
- 回放并重现问题
- 分析根本原因

### 场景4：数据集生成
- 批量生成TUM格式数据
- 用于ML模型训练
- 生成基准数据集

## 📖 文档结构

```
文档层级：
├─ 本文件 (PROJECT_OVERVIEW.md)
│  └─ 系统级概述、架构、设计理念
│
├─ GUI_README.md
│  └─ 功能详解、使用指南、常见问题
│
├─ QUICK_START.md
│  └─ 快速开始、实际例子、常用命令
│
└─ 代码注释
   └─ 函数级文档、实现细节
```

## 🔍 诊断工具

### 集成的诊断功能

```python
# 话题监控中的诊断信息
- 发布频率实时检测
- 消息类型显示
- 活跃状态指示
- 故障自动标记

# 录制管理中的诊断信息
- 进程状态显示
- 文件大小实时统计
- 时长计算
- 问题自动提示

# 分析工具中的诊断信息
- 转换日志输出
- 分析命令显示
- 结果状态反馈
```

## 🎓 学习资源

### 相关技术栈
- ROS通信框架
- rosbag数据录制
- evo_traj轨迹评估
- PyQt5 GUI开发
- Python多线程编程

### 推荐阅读
1. ROS Official Documentation
2. rosbag Cookbook
3. evo Documentation
4. PyQt5 Official Docs

## 📞 支持与反馈

### 反馈渠道
- Issue报告
- 功能建议
- Bug修复

### 常见问题快速解答
详见 `GUI_README.md` 的"常见问题"部分

---

**文档版本**: v1.0
**最后更新**: 2025-01-05
**维护者**: AutoFly Team
**许可证**: 与catkin_ws_dyn相同
