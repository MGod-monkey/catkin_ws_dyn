#!/bin/bash
# 简化的GUI启动脚本 - 适用于已配置的环境

# 获取脚本目录
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "========================================"
echo "ROS轨迹管理工具启动脚本（简化版）"
echo "========================================"
echo ""

# 检查ROS环境
if [ -z "$ROS_DISTRO" ]; then
    echo "⚠ ROS环境未加载，正在加载..."
    source /opt/ros/noetic/setup.bash
    if [ -f "$SCRIPT_DIR/../../devel/setup.bash" ]; then
        source "$SCRIPT_DIR/../../devel/setup.bash"
    fi
fi

echo "ROS_DISTRO: $ROS_DISTRO"
echo ""

# 检查roscore
echo "检查ROS Master..."
if ! pgrep -x "roscore" > /dev/null 2>&1; then
    echo "⚠ roscore 未运行"
    echo ""
    echo "请在新终端中运行:"
    echo "  roscore"
    echo ""
    echo "然后重新运行此脚本"
    exit 1
fi
echo "✓ roscore 正在运行"
echo ""

# 启动GUI
echo "启动 GUI..."
cd "$SCRIPT_DIR"
python3 trajectory_manager_advanced.py





