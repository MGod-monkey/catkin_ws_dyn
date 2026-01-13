# 检测框融合控制参数说明

## 概述

添加了一个新的参数 `enable_fusion` 来控制是否融合 UV 检测器和 DBSCAN 检测器的结果。

## 参数说明

### `enable_fusion` 参数

**位置**: `/cfg/detector_param.yaml`

**类型**: `bool`

**默认值**: `false`

**说明**:
- `true`: 启用融合模式
  - UV 检测器和 DBSCAN 检测器的结果进行融合
  - 需要两个检测器都有有效的检测框才能进行融合
  - 融合后的检测框会进行 IOU 匹配，只有匹配度高的才会被保留
  - 这是原始的行为

- `false`: 禁用融合模式（推荐用于对比实验）
  - 直接使用 DBSCAN 检测器的原始结果
  - 不进行 UV 检测器的融合
  - `/dynamic_bboxes` 话题将包含 DBSCAN 的检测框
  - 这样可以获得纯粹的 DBSCAN 检测结果

## 工作流程

### 启用融合 (enable_fusion: true)

```
DBSCAN 检测框 ──┐
                ├─→ filterBBoxes() ──→ IOU 匹配 ──→ 融合 ──→ filteredBBoxes_
UV 检测框 ──────┘
                                                          ↓
                                                    动态分类 (classificationCB)
                                                          ↓
                                                    /dynamic_bboxes 话题
```

### 禁用融合 (enable_fusion: false)

```
DBSCAN 检测框 ──→ filterBBoxes() ──→ filteredBBoxes_
                                          ↓
                                    动态分类 (classificationCB)
                                          ↓
                                    /dynamic_bboxes 话题
```

## 配置示例

### 对比实验配置

```yaml
# 仅使用 DBSCAN 检测框（不融合）
enable_fusion: false

# 其他检测参数保持不变
dbscan_min_points_cluster: 10
dbscan_search_range_epsilon: 0.05
```

### 融合模式配置

```yaml
# 启用融合
enable_fusion: true

# 融合相关参数
filtering_BBox_IOU_threshold: 0.5  # IOU 匹配阈值
```

## 输出话题

### `/onboard_detector/dbscan_bboxes`
- 始终发布原始 DBSCAN 检测框（不受 `enable_fusion` 影响）

### `/onboard_detector/dynamic_bboxes`
- 当 `enable_fusion: true` 时：融合后的动态检测框
- 当 `enable_fusion: false` 时：DBSCAN 检测框经过动态分类后的结果

## 代码位置

- **头文件**: `/include/onboard_detector/dynamicDetector.h` (第 129 行)
- **实现文件**: `/include/onboard_detector/dynamicDetector.cpp`
  - 参数初始化: 第 517-523 行
  - 融合控制逻辑: 第 1187-1337 行
- **配置文件**: `/cfg/detector_param.yaml` (第 92 行)

## 使用建议

### 对比实验

如果你想进行对比实验，比较 DBSCAN 单独检测与融合检测的差异：

1. **第一组实验**：设置 `enable_fusion: false`
   - 获得纯 DBSCAN 检测结果
   - 用于基准测试

2. **第二组实验**：设置 `enable_fusion: true`
   - 获得融合后的检测结果
   - 用于对比分析

### 性能优化

- 禁用融合可以减少计算量（跳过 IOU 匹配和融合过程）
- 如果只需要 DBSCAN 结果，建议设置 `enable_fusion: false`

## 修改记录

- **2024-11-13**: 添加 `enable_fusion` 参数，支持灵活切换融合模式
