#!/bin/bash
# 启动轨迹管理GUI工具的脚本 - 包含自动启动跟踪节点

# 获取脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"

echo "========================================"
echo "ROS轨迹管理工具启动脚本"
echo "========================================"
echo ""

# 设置工作空间
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$PROJECT_DIR

# 确保ROS环境已加载
if [ -z "$ROS_DISTRO" ]; then
    echo "正在加载ROS环境..."
    source /opt/ros/noetic/setup.bash
    if [ -f "$PROJECT_DIR/devel/setup.bash" ]; then
        source $PROJECT_DIR/devel/setup.bash
    fi
    echo "✓ ROS环境已加载"
else
    echo "✓ ROS环境已就绪 (ROS_DISTRO: $ROS_DISTRO)"
fi
echo ""

# 检查并启动ROS Master
echo "检查ROS Master状态..."

# 首先尝试连接到已存在的roscore
ROSCORE_RUNNING=0

# 方法1：检查是否能连接到localhost:11311
if timeout 1 bash -c "echo > /dev/tcp/localhost/11311" 2>/dev/null; then
    echo "✓ ROS Master 已在运行（localhost:11311）"
    ROSCORE_RUNNING=1
else
    # 方法2：尝试执行rosnode list
    if rosnode list > /dev/null 2>&1; then
        echo "✓ ROS Master 已在运行（通过rosnode list验证）"
        ROSCORE_RUNNING=1
    else
        # 方法3：检查进程
        if pgrep -f "roscore" > /dev/null 2>&1; then
            echo "⚠ ROS Master 进程在运行，但无法连接"
            echo "  尝试等待3秒让其完全启动..."
            sleep 3
            
            if timeout 1 bash -c "echo > /dev/tcp/localhost/11311" 2>/dev/null; then
                echo "✓ ROS Master 已连接"
                ROSCORE_RUNNING=1
            fi
        fi
    fi
fi

# 如果roscore未在运行，启动它
if [ $ROSCORE_RUNNING -eq 0 ]; then
    echo "ROS Master 未运行，正在启动..."
    
    # 清理旧的ROS日志（如果超过1GB）
    if [ -d "$HOME/.ros/log" ]; then
        LOG_SIZE=$(du -sh "$HOME/.ros/log" 2>/dev/null | cut -f1)
        if [[ "$LOG_SIZE" == *"G"* ]] || [[ "$LOG_SIZE" == *"T"* ]]; then
            echo ""
            echo "⚠️ ROS日志超过1GB"
            echo "  建议运行: rosclean purge"
            echo ""
        fi
    fi
    
    # 启动roscore
    roscore &
    ROSCORE_PID=$!
    echo "✓ roscore已启动 (PID: $ROSCORE_PID)"
    
    # 等待roscore启动
    echo "等待ROS Master启动..."
    for i in {1..30}; do
        if timeout 1 bash -c "echo > /dev/tcp/localhost/11311" 2>/dev/null; then
            echo "✓ ROS Master 连接成功"
            break
        fi
        if [ $i -eq 30 ]; then
            echo "✗ ROS Master 启动超时"
            exit 1
        fi
        sleep 1
    done
fi
echo ""

# 检查和安装Python依赖
echo "检查Python依赖..."
python3 << 'PYEOF'
import sys
import subprocess

required_packages = {
    'PyQt5': 'PyQt5',
    'evo': 'evo',
}

missing = []
for module, package in required_packages.items():
    try:
        __import__(module)
        print(f"✓ {package} 已安装")
    except ImportError:
        missing.append(package)
        print(f"✗ {package} 未安装，正在安装...")

if missing:
    print("\n正在安装缺失的包...")
    try:
        subprocess.check_call([sys.executable, '-m', 'pip', 'install', '-q'] + missing)
        print("✓ 依赖包安装完成")
    except subprocess.CalledProcessError as e:
        print(f"✗ 安装失败: {e}")
        print("请手动运行: pip install " + " ".join(missing))
        sys.exit(1)
PYEOF

if [ $? -ne 0 ]; then
    echo "✗ Python依赖检查失败"
    exit 1
fi
echo ""

# 验证rospy
echo "检查rospy..."
python3 -c "import rospy; print('✓ rospy 可用')" || {
    echo "✗ rospy 不可用"
    exit 1
}
echo ""

# 启动动态物体跟踪节点（在后台）
echo "启动动态物体跟踪节点..."

# 使用 get_all.py（更稳定，能正常发布话题）
TRACKER_SCRIPT="$HOME/shiyan_data/shell_file/get_all.py"

# 检查跟踪节点脚本是否存在
if [ ! -f "$TRACKER_SCRIPT" ]; then
    echo "⚠ get_all.py 不存在: $TRACKER_SCRIPT"
    # 尝试使用备用脚本
    TRACKER_SCRIPT="$SCRIPT_DIR/dynamic_object_tracker.py"
    if [ ! -f "$TRACKER_SCRIPT" ]; then
        echo "⚠ 两个跟踪脚本都不存在，跳过启动跟踪节点"
        TRACKER_SCRIPT=""
    fi
fi

if [ ! -z "$TRACKER_SCRIPT" ] && [ -f "$TRACKER_SCRIPT" ]; then
    # 检查跟踪节点是否已在运行
    if ! pgrep -f "get_all\.py\|dynamic_object_tracker" > /dev/null 2>&1; then
        # 在后台启动跟踪节点
        echo "启动: $TRACKER_SCRIPT"
        python3 "$TRACKER_SCRIPT" > /tmp/tracker.log 2>&1 &
        TRACKER_PID=$!
        echo "✓ 跟踪节点已启动 (PID: $TRACKER_PID)"
        
        # 等待跟踪节点启动
        echo "等待跟踪节点初始化..."
        sleep 3
        
        # 验证跟踪节点是否成功启动
        if pgrep -f "get_all\.py\|dynamic_object_tracker" > /dev/null 2>&1; then
            echo "✓ 跟踪节点运行正常"
        else
            echo "⚠ 跟踪节点可能启动失败，查看日志: tail -f /tmp/tracker.log"
        fi
    else
        echo "✓ 跟踪节点已在运行"
        TRACKER_PID=$(pgrep -f "get_all\.py\|dynamic_object_tracker" | head -1)
    fi
else
    echo "⚠ 未能启动跟踪节点，请确保脚本存在"
fi
echo ""

# 显示启动信息
echo "========================================"
echo "✓ 所有检查通过，启动GUI..."
echo "========================================"
echo ""
echo "后台进程:"
echo "  - ROS Master (PID: ${ROSCORE_PID:-已运行})"
echo "  - 跟踪节点 (PID: ${TRACKER_PID:-已运行})"
echo ""

# 启动GUI
cd "$SCRIPT_DIR"
python3 trajectory_manager_advanced.py

# 清理（如果我们启动了roscore和跟踪节点）
echo ""
echo "清理后台进程..."

if [ ! -z "$TRACKER_PID" ] && kill -0 $TRACKER_PID 2>/dev/null; then
    echo "正在关闭跟踪节点..."
    kill $TRACKER_PID 2>/dev/null || true
fi

if [ ! -z "$ROSCORE_PID" ] && kill -0 $ROSCORE_PID 2>/dev/null; then
    echo "正在关闭roscore..."
    kill $ROSCORE_PID 2>/dev/null || true
fi

echo "✓ 清理完成"
