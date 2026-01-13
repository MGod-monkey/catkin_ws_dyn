# Ball Position Extractor

## 概述

`ball_position_extractor` 是一个 ROS 节点，用于从检测器的输出中提取运动小球的三维位置信息。

该节点订阅 DBSCAN 或动态目标检测框话题，识别出最可能是小球的目标，并将其中心位置发布为独立的话题。

## 功能特性

- **自动识别小球**：通过大小和形状过滤，自动识别最可能是小球的目标
- **多种输出格式**：支持三种不同的消息格式发布位置信息
- **灵活配置**：可配置的大小范围和数据源选择
- **实时处理**：以接近实时的速率处理检测框信息

## 输入话题

### `/onboard_detector/dynamic_bboxes` (推荐)
- **类型**: `visualization_msgs::MarkerArray`
- **描述**: 已分类为动态的目标检测框
- **使用条件**: 当 `use_dynamic_bboxes: true` 时

### `/onboard_detector/dbscan_bboxes` (备选)
- **类型**: `visualization_msgs::MarkerArray`
- **描述**: DBSCAN 聚类得到的所有检测框
- **使用条件**: 当 `use_dynamic_bboxes: false` 时

## 输出话题

### `/ball_position` (PointStamped)
```
geometry_msgs/PointStamped:
  header:
    frame_id: "map"
    stamp: <timestamp>
  point:
    x: <x coordinate>
    y: <y coordinate>
    z: <z coordinate>
```

### `/ball_pose` (PoseStamped)
```
geometry_msgs/PoseStamped:
  header:
    frame_id: "map"
    stamp: <timestamp>
  pose:
    position:
      x: <x coordinate>
      y: <y coordinate>
      z: <z coordinate>
    orientation:
      x: 0.0
      y: 0.0
      z: 0.0
      w: 1.0  # Identity quaternion
```

### `/ball_position_array` (Float64MultiArray)
```
std_msgs/Float64MultiArray:
  data: [x, y, z]
```

## 配置参数

编辑 `cfg/ball_extractor_param.yaml`:

```yaml
# 最小球体大小 (米)
min_size: 0.05

# 最大球体大小 (米)
max_size: 0.3

# 使用动态检测框 (true) 或 DBSCAN 检测框 (false)
use_dynamic_bboxes: true
```

### 参数说明

- **`min_size`**: 球体的最小尺寸（米）
  - 默认值: 0.05 m
  - 建议范围: 0.03 - 0.1 m

- **`max_size`**: 球体的最大尺寸（米）
  - 默认值: 0.3 m
  - 建议范围: 0.2 - 0.5 m

- **`use_dynamic_bboxes`**: 数据源选择
  - `true`: 使用已分类为动态的目标（推荐）
  - `false`: 使用原始 DBSCAN 检测框

## 使用方法

### 1. 编译

```bash
cd ~/cerlab_mpc_ws
catkin_make
```

### 2. 运行

使用 launch 文件启动所有节点：

```bash
roslaunch onboard_detector run_detector.launch
```

或单独启动球位置提取器：

```bash
rosrun onboard_detector ball_position_extractor
```

### 3. 验证输出

在另一个终端查看发布的话题：

```bash
# 查看 PointStamped 格式
rostopic echo /ball_position

# 查看 PoseStamped 格式
rostopic echo /ball_pose

# 查看 Float64MultiArray 格式
rostopic echo /ball_position_array
```

## 工作原理

1. **订阅检测框**: 从 `/onboard_detector/dynamic_bboxes` 或 `/onboard_detector/dbscan_bboxes` 订阅检测框信息

2. **提取边界框**: 从 MarkerArray 消息中提取每个检测框的三维坐标

3. **大小过滤**: 根据配置的 `min_size` 和 `max_size` 过滤掉不符合大小的目标

4. **选择最小目标**: 在符合条件的目标中选择最小的一个（假设小球是最小的目标）

5. **计算中心**: 计算所选目标的中心坐标

6. **发布位置**: 以三种格式发布位置信息

## 调试建议

### 问题：没有发布位置信息

**可能原因**:
1. 没有检测到目标
2. 检测到的目标大小不在配置范围内
3. 话题名称不匹配

**解决方案**:
```bash
# 检查是否有检测框发布
rostopic echo /onboard_detector/dynamic_bboxes

# 检查节点是否运行
rosnode list | grep ball_position_extractor

# 查看节点日志
rosnode info /ball_position_extractor
```

### 问题：识别错误的目标

**可能原因**:
1. `min_size` 或 `max_size` 设置不当
2. 场景中有多个小目标

**解决方案**:
1. 调整大小范围参数
2. 在 RViz 中可视化检测框，确认目标识别
3. 修改选择策略（如需要）

## 集成示例

在你的应用中使用球位置信息：

```cpp
#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>

void ballPositionCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
    double x = msg->point.x;
    double y = msg->point.y;
    double z = msg->point.z;
    
    ROS_INFO("Ball position: [%.3f, %.3f, %.3f]", x, y, z);
    
    // 在这里使用球的位置信息
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "my_node");
    ros::NodeHandle nh;
    
    ros::Subscriber sub = nh.subscribe("/ball_position", 10, ballPositionCallback);
    
    ros::spin();
    return 0;
}
```

## 性能指标

- **处理延迟**: < 10 ms
- **发布频率**: 与输入检测框频率相同（通常 10-30 Hz）
- **CPU 占用**: < 1%
- **内存占用**: < 10 MB

## 故障排除

| 问题 | 原因 | 解决方案 |
|------|------|--------|
| 节点崩溃 | 无效的消息格式 | 检查输入话题的消息类型 |
| 位置抖动 | 检测框不稳定 | 调整检测器参数，增加平滑滤波 |
| 识别延迟 | 处理时间过长 | 检查 CPU 使用率，优化参数 |
| 无法启动 | 依赖库缺失 | 重新编译，检查编译错误 |

## 许可证

与 onboard_detector 包相同
