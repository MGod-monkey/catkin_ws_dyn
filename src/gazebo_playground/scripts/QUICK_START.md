# 快速开始指南

## ⚡ 30秒快速启动

```bash
# 1. 安装依赖（第一次运行）
pip install PyQt5 evo

# 2. 启动GUI（推荐高级版）
cd ~/catkin_ws_dyn/src/gazebo_playground/scripts
python3 trajectory_manager_advanced.py

# 或使用启动脚本
chmod +x start_gui.sh
./start_gui.sh
```

## 📊 三步完成数据采集

### 第1步：选择话题
```
标签页：📊 话题监控
1. 点击"立即检测"
2. 点击"仅选活跃"（自动选择有数据的话题）
3. 或手动勾选需要的话题
```

### 第2步：录制数据
```
标签页：📝 录制管理
1. 设置输出路径（可选，默认 ~/rosbag_recordings）
2. 点击"▶ 开始录制"
3. 观察时长和文件大小
4. 点击"■ 停止录制"
```

### 第3步：分析数据
```
标签页：📈 轨迹分析
1. 选择bag文件
2. 选择参考轨迹
3. 勾选要对比的轨迹
4. 点击"开始分析"
```

## 🎯 实际操作例子

### 场景1：完整数据采集流程
```
1. 启动仿真环境
   source ~/catkin_ws_dyn/devel/setup.bash
   ~/catkin_ws_dyn/src/gazebo_playground/launch/dyn_sim.sh

2. 启动追踪节点
   python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/dynamic_object_tracker.py

3. 启动GUI
   python3 ~/catkin_ws_dyn/src/gazebo_playground/scripts/trajectory_manager_advanced.py

4. 在GUI中：
   - 话题监控 → 点击"立即检测" → "仅选活跃" → 5秒等待检测
   - 录制管理 → "▶ 开始录制" → 等待30秒 → "■ 停止录制"
   - 轨迹分析 → 选择bag文件 → "开始分析"
```

### 场景2：只分析已有的bag文件
```
1. 启动GUI
   python3 trajectory_manager_advanced.py

2. 轨迹分析标签页：
   - 浏览 → 选择已有的 .bag 文件
   - 设置参考轨迹和对比轨迹
   - 点击"开始分析"
```

## 🔧 常用命令速查

| 操作 | GUI位置 | 按钮/菜单 |
|------|--------|---------|
| 刷新话题列表 | 话题监控 | "立即检测" |
| 自动选择活跃话题 | 话题监控 | "仅选活跃" |
| 开始录制 | 录制管理 | "▶ 开始录制" |
| 停止录制 | 录制管理 | "■ 停止录制" |
| 转换TUM格式 | 轨迹分析 | "转换为TUM格式" |
| 分析轨迹 | 轨迹分析 | "开始分析" |

## 📌 重要提示

### ✅ 检查清单
- [ ] ROS Master已启动
- [ ] 追踪节点已运行
- [ ] 话题有数据（绿色状态）
- [ ] 输出路径可写
- [ ] evo已安装

### ⚠️ 常见问题

**Q: 为什么话题显示为橙色？**
→ 话题无数据或频率太低，检查节点是否正常运行

**Q: 能否同时录制多个频率不同的话题？**
→ 可以！GUI会自动处理不同频率的话题

**Q: 录制的bag文件在哪里？**
→ 默认在 `~/rosbag_recordings/`，支持自定义路径

**Q: 分析后的结果文件在哪？**
→ 与bag文件同目录，格式为 `evo_traj_*.tum`

## 🌟 性能优化建议

### 录制优化
- 只选择需要的话题（减少磁盘I/O）
- 使用SSD存储bag文件
- 定期清理旧的bag文件

### 分析优化
- 分析前转换为TUM格式
- 长时间录制的数据建议分段分析
- 检查磁盘空间（大数据集可能需要2-3倍空间）

## 📚 更多信息

详细文档：见 `GUI_README.md`
命令行模式：见 `dynamic_object_tracker.py`

## 🚀 进阶使用

### 批量分析多个文件
```python
# 编写Python脚本使用evo_traj API
import subprocess

bag_files = [
    'recording_001.bag',
    'recording_002.bag',
    'recording_003.bag'
]

for bag_file in bag_files:
    cmd = ['evo_traj', 'bag', bag_file, 
           '/dynamic_sphere/pose_py', '/obj_states_pose',
           '-a', '--ref', '/dynamic_person/pose_py',
           '--save_as_tum']
    subprocess.run(cmd)
```

### 自定义分析脚本
```bash
# 仅转换不分析
evo_traj bag your_file.bag /topic1 /topic2 --save_as_tum

# 生成HTML报告
evo_traj bag your_file.bag /topic1 /topic2 \
  -a --ref /ref_topic \
  --plot_mode xyz \
  --save_plot plot_result.png
```

---

**需要帮助？** 查看GUI_README.md或运行：
```bash
python3 trajectory_manager_advanced.py --help
```
