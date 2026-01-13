# 动态障碍物速度阈值调整指南

## 问题描述
在仿真中，当小球速度过慢时无法被检测为动态障碍物。这是因为系统使用速度阈值来判断障碍物是否为动态。

## 关键参数位置

### 1. 配置文件
**文件路径**: `/home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/cfg/detector_param.yaml`

**关键参数**（第75-80行）：
```yaml
# 分类
frame_skip: 5                           # 比较2个点云时跳过的帧数
dynamic_velocity_threshold: 0.15        # 🔑 动态速度阈值 (m/s)
dynamic_voting_threshold: 0.8           # 🔑 动态投票阈值 (0-1)
maximum_skip_ratio: 0.5                 # 被分类为动态的跳过点的上限 (0-1)
frames_force_dynamic: 10                # 盒子历史中搜索动态障碍物的范围
frames_force_dynamic_check_range: 30    # 强制动态障碍的阈值
dynamic_consistency_threshold: 5        # 🔑 连续k帧被投票为动态的一致性阈值
```

### 2. 代码文件
**头文件**: `/home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/include/onboard_detector/dynamicDetector.h`
- 第111行: `double dynaVelThresh_;` - 速度阈值变量
- 第112行: `double dynaVoteThresh_;` - 投票阈值变量
- 第126行: `int dynamicConsistThresh_;` - 一致性阈值变量

**实现文件**: `/home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/include/onboard_detector/dynamicDetector.cpp`
- 第331行: 读取 `dynamic_velocity_threshold` 参数（默认0.35 m/s）
- 第340行: 读取 `dynamic_voting_threshold` 参数（默认0.8）
- 第465行: 读取 `dynamic_consistency_threshold` 参数（默认5帧）

## 动态判定逻辑

系统使用**三级判定机制**来识别动态障碍物：

### 第一级：点云速度投票（第922行）
```cpp
if (Vcur.norm() > this->dynaVelThresh_){
    ++votes;
}
```
- 对每个点计算速度，如果速度 > `dynamic_velocity_threshold`，则投票+1

### 第二级：综合判定（第937行）
```cpp
if (voteRatio >= this->dynaVoteThresh_ && 
    velNorm >= this->dynaVelThresh_ && 
    double(numSkip)/double(numPoints) < this->maxSkipRatio_){
    this->boxHist_[i][0].is_dynamic_candidate = true;
}
```
**三个条件必须同时满足**：
1. **投票率** ≥ `dynamic_voting_threshold` (默认0.8，即80%的点超过速度阈值)
2. **卡尔曼滤波估计的速度** ≥ `dynamic_velocity_threshold` (默认0.15 m/s)
3. **跳过点比率** < `maximum_skip_ratio` (默认0.5，即50%以内)

### 第三级：一致性检查（第941-948行）
```cpp
if (dynaConsistCount == this->dynamicConsistThresh_){
    this->boxHist_[i][0].is_dynamic = true;
    dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
}
```
- 必须连续 `dynamic_consistency_threshold` 帧（默认5帧）都被判定为动态候选
- 才最终确认为动态障碍物

## 调整方案

### 方案1: 降低速度阈值（推荐）
如果要检测更慢的小球，修改配置文件第75行：
```yaml
dynamic_velocity_threshold: 0.08  # 从0.15降低到0.08 m/s
```

**效果**: 速度 > 0.08 m/s 的障碍物可被识别为动态

### 方案2: 降低投票率要求
修改配置文件第76行：
```yaml
dynamic_voting_threshold: 0.6  # 从0.8降低到0.6 (60%的点)
```

**效果**: 只需60%的点满足速度条件即可判定为动态（更宽松）

### 方案3: 降低一致性要求
修改配置文件第80行：
```yaml
dynamic_consistency_threshold: 3  # 从5降低到3帧
```

**效果**: 只需连续3帧判定为动态即可确认（响应更快）

### 方案4: 组合调整（针对慢速小球）
```yaml
dynamic_velocity_threshold: 0.05      # 降低速度阈值
dynamic_voting_threshold: 0.5         # 降低投票率要求
dynamic_consistency_threshold: 3      # 降低一致性要求
maximum_skip_ratio: 0.6               # 提高跳过点容忍度
```

## 参数建议值

根据小球速度范围选择合适的阈值：

| 小球速度范围 | dynamic_velocity_threshold | dynamic_voting_threshold | dynamic_consistency_threshold |
|------------|---------------------------|-------------------------|------------------------------|
| 0.2-1.0 m/s | 0.15 (默认)                | 0.8 (默认)               | 5 (默认)                      |
| 0.1-0.5 m/s | 0.08                      | 0.7                     | 4                            |
| 0.05-0.3 m/s | 0.04                      | 0.6                     | 3                            |
| < 0.1 m/s   | 0.02                      | 0.5                     | 3                            |

## 注意事项

⚠️ **降低阈值的副作用**：
1. **误检增加**: 可能将静态障碍物的测量噪声误判为动态
2. **计算负担**: 需要跟踪更多动态候选目标
3. **稳定性下降**: 动态判定可能出现抖动

💡 **建议**：
- 先只调整 `dynamic_velocity_threshold`
- 观察效果后再逐步调整其他参数
- 保存原始参数值便于回滚

## 修改步骤

1. **备份配置文件**:
```bash
cp /home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/cfg/detector_param.yaml \
   /home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/cfg/detector_param.yaml.bak
```

2. **编辑配置文件**:
```bash
nano /home/laohanba/cerlab_mpc_ws/src/Intent-MPC/onboard_detector/cfg/detector_param.yaml
```

3. **重新编译**（如果代码有改动）:
```bash
cd /home/laohanba/cerlab_mpc_ws
catkin build onboard_detector
```

4. **重启节点**:
```bash
roslaunch onboard_detector your_launch_file.launch
```

5. **验证参数**:
启动后检查终端输出，应该看到：
```
[onboard_detector]: The velocity threshold for dynamic classification is set to: 0.08
```

## 调试命令

查看动态障碍物检测结果：
```bash
# 查看动态边界框
rostopic echo /onboard_detector/dynamic_bboxes

# 查看动态位置
rostopic echo /onboard_detector/dynamic_positions

# 在RViz中可视化
rviz
```

## 相关文件清单

- 配置: `cfg/detector_param.yaml`
- 头文件: `include/onboard_detector/dynamicDetector.h`
- 实现: `include/onboard_detector/dynamicDetector.cpp`
- 本指南: `DYNAMIC_VELOCITY_THRESHOLD_GUIDE.md`
