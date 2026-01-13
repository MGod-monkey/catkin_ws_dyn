# ROS轨迹管理工具 - 完整指南

## 📌 概述

这是一套为AutoFly动态物体追踪仿真平台设计的完整GUI管理工具。它简化了ROS话题录制、转换和分析的整个工作流程。

**核心功能**:
- 🔍 **话题监控**: 实时检测话题状态和发布频率
- 📝 **录制管理**: 一键启动/停止rosbag录制
- 📈 **轨迹分析**: 自动转换和分析轨迹数据

---

## 📂 文件清单

### 📄 主程序文件

| 文件 | 说明 |
|------|------|
| `trajectory_manager_advanced.py` | ⭐ 主应用程序（推荐使用） |
| `trajectory_manager_gui.py` | 基础版本（备用） |
| `dynamic_object_tracker.py` | 核心跟踪节点 |

### 🚀 启动脚本

| 文件 | 说明 | 何时使用 |
|------|------|--------|
| `start_gui.sh` | 完整启动脚本 | 第一次使用 |
| `run_gui_simple.sh` | 简化启动脚本 | roscore已运行 |
| `install_dependencies.sh` | 依赖安装脚本 | 环境配置 |

### 📚 文档文件

| 文件 | 内容 | 何时查看 |
|------|------|--------|
| `README_GUI_TOOLS.md` | 本文件，总体指南 | 开始使用 |
| `STARTUP_GUIDE.md` | 各种启动方式详解 | 启动问题 |
| `QUICK_START.md` | 快速开始（3步启动） | 快速上手 |
| `GUI_README.md` | 功能详细说明 | 学习功能 |
| `INSTALLATION_GUIDE.md` | 完整安装说明 | 安装问题 |
| `TROUBLESHOOTING.md` | 故障排除指南 | 遇到问题 |
| `PROJECT_OVERVIEW.md` | 系统架构和设计 | 深入理解 |

### 🔧 工具脚本

| 文件 | 功能 |
|------|------|
| `check_environment.py` | 环境诊断工具 |

---

## 🎯 使用流程

### 第1步：首次安装和诊断

```bash
# 1. 进入脚本目录
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts

# 2. 运行环境诊断
python3 check_environment.py

# 3. 查看诊断结果（所有项应该为 ✓）
```

如果诊断失败，参考 `TROUBLESHOOTING.md`

### 第2步：启动应用

```bash
# 方式A：完整启动（推荐第一次使用）
./start_gui.sh

# 方式B：简化启动（roscore已运行）
./run_gui_simple.sh

# 方式C：直接运行
python3 trajectory_manager_advanced.py
```

### 第3步：使用GUI完成工作

#### 话题监控标签页
1. 点击"立即检测"
2. 观察话题列表
3. 点击"仅选活跃"自动选择有数据的话题

#### 录制管理标签页
1. 设置输出路径（可选）
2. 点击"▶ 开始录制"
3. 等待数据录制
4. 点击"■ 停止录制"

#### 轨迹分析标签页
1. 选择bag文件
2. 设置参考轨迹
3. 选择要对比的轨迹
4. 点击"开始分析"查看结果

---

## 📖 文档导航

### 快速参考
- **想立即启动？** → `QUICK_START.md`
- **启动遇到问题？** → `STARTUP_GUIDE.md`

### 功能学习
- **想了解功能？** → `GUI_README.md`
- **需要详细说明？** → `PROJECT_OVERVIEW.md`

### 问题解决
- **遇到错误？** → `TROUBLESHOOTING.md`
- **安装有问题？** → `INSTALLATION_GUIDE.md`

### 第一次使用
建议按以下顺序阅读：
1. `README_GUI_TOOLS.md` (本文) - 获得总体概念
2. `QUICK_START.md` - 快速上手
3. `GUI_README.md` - 了解各个功能

---

## ⚡ 最快启动方式

```bash
# 一行命令启动
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

该脚本会自动：
- ✓ 加载ROS环境
- ✓ 启动或检测ROS Master
- ✓ 安装缺失的依赖
- ✓ 启动GUI应用

---

## 🔍 快速诊断

如果启动失败，运行诊断脚本：

```bash
python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/check_environment.py
```

它会告诉您：
- Python环境是否正确
- PyQt5是否已安装
- evo是否可用
- ROS是否正常运行
- 话题是否有数据

---

## 📋 系统需求

### 硬件
- CPU: 4核以上
- 内存: 8GB以上
- 磁盘: 20GB+（用于数据存储）

### 软件
- Ubuntu 20.04 LTS 或更高
- ROS Noetic
- Python 3.6+
- PyQt5

---

## 🛠️ 依赖安装

### 自动安装（推荐）
```bash
bash ~/catkin_ws_dyn/src/gazebo_playground/scripts/install_dependencies.sh
```

### 手动安装
```bash
# Python依赖
pip3 install PyQt5 evo

# ROS依赖
sudo apt-get install ros-noetic-rosbag python3-rosbag
```

---

## 🚀 三种启动方式对比

| 方式 | 命令 | 何时使用 | 优点 | 缺点 |
|------|------|--------|------|------|
| **完整启动** | `./start_gui.sh` | 第一次或完整启动 | 自动处理一切 | 启动较慢 |
| **简化启动** | `./run_gui_simple.sh` | roscore已运行 | 快速启动 | 需要roscore运行 |
| **直接运行** | `python3 trajectory_manager_advanced.py` | 开发调试 | 最快 | 需要手动配置 |

---

## 💡 常用命令

### 环境检查
```bash
python3 check_environment.py
```

### 启动GUI
```bash
./start_gui.sh
```

### 查看ROS话题
```bash
rostopic list
rostopic hz /topic_name
```

### 启动ROS Master
```bash
roscore
```

### 清理ROS日志
```bash
rosclean purge
```

---

## 🎓 典型工作流程

### 完整的数据采集和分析流程

**终端1 - 启动仿真**
```bash
source ~/catkin_ws_dyn/devel/setup.bash
~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh
```

**终端2 - 启动跟踪节点**
```bash
cd ~/catkin_ws_dyn
source devel/setup.bash
python3 src/gazebo_playground/scripts/dynamic_object_tracker.py
```

**终端3 - 启动GUI**
```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

**在GUI中**:
1. 话题监控 → 点击"立即检测" → "仅选活跃"
2. 录制管理 → "▶ 开始录制" → 等待30秒 → "■ 停止录制"
3. 轨迹分析 → 选择bag文件 → "开始分析"

---

## 🔒 安全性说明

- ✓ 无需sudo权限运行
- ✓ 所有文件操作在用户目录
- ✓ ROS通信使用本地连接
- ✓ 自动处理进程清理

---

## 🐛 常见问题

### Q1: GUI无法打开
**A**: 运行 `check_environment.py` 检查环境，参考 `TROUBLESHOOTING.md`

### Q2: 话题无数据
**A**: 确保Gazebo仿真和跟踪节点都已启动

### Q3: 录制失败
**A**: 检查输出路径权限，运行 `chmod 755 ~/rosbag_recordings`

### Q4: 分析出错
**A**: 确保bag文件有效，运行 `rosbag info your_file.bag`

---

## 📞 获取帮助

1. **查看相关文档** - 大多数问题都有详细说明
2. **运行诊断脚本** - `check_environment.py`
3. **检查日志** - `~/.ros/log/` 或 `~/.cache/pip/`
4. **查看故障排除指南** - `TROUBLESHOOTING.md`

---

## 📝 版本信息

- **工具版本**: 1.0
- **创建日期**: 2025-01-05
- **ROS版本**: Noetic
- **Python版本**: 3.6+
- **PyQt5版本**: 5.15.0+

---

## 🎉 下一步

### 新用户
1. 阅读 `QUICK_START.md`
2. 运行 `check_environment.py`
3. 执行 `./start_gui.sh`

### 进阶用户
1. 阅读 `GUI_README.md`
2. 学习 `PROJECT_OVERVIEW.md`
3. 自定义脚本和功能

### 遇到问题
1. 查阅 `TROUBLESHOOTING.md`
2. 运行诊断脚本
3. 检查相关文档

---

## 🎊 总结

这套工具完全自动化了从话题录制到轨迹分析的全过程。只需一个脚本启动，就能实现：

```
启动GUI → 选择话题 → 启动录制 → 停止录制 → 分析数据 → 查看结果
```

所有繁琐的命令行操作都被优雅的GUI界面替代。

**现在就开始使用吧！**
```bash
~/catkin_ws_dyn/src/gazebo_playground/scripts/start_gui.sh
```

---

**需要帮助？** 查看上方文档表格，找到相关的文档文件阅读。

**有建议？** 欢迎提交issue或联系开发团队。

**祝您使用愉快！** 🚀





