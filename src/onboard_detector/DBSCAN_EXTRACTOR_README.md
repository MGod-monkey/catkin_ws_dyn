# DBSCAN 位置提取器

## 功能
从 `/onboard_detector/dbscan_bboxes` 话题中提取最小的动态障碍物位置信息。

## 输出话题

- **`/dbscan_object_position`** (PointStamped) - 点坐标格式
- **`/dbscan_object_pose`** (PoseStamped) - 位姿格式  
- **`/dbscan_object_position_array`** (Float64MultiArray) - 数组格式 [x, y, z]

## 配置参数

编辑 `cfg/ball_extractor_param.yaml`:

```yaml
min_size: 0.05  # 最小尺寸 (米)
max_size: 0.3   # 最大尺寸 (米)
```

## 使用

```bash
# 编译
catkin_make

# 运行
roslaunch onboard_detector run_detector.launch

# 查看输出
rostopic echo /dbscan_object_position
```

## 工作原理
1. 订阅 DBSCAN 检测框
2. 过滤大小范围内的目标
3. 选择最小的目标（假设为运动小球）
4. 发布其中心位置到三个话题
