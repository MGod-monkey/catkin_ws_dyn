#!/bin/bash
# 轨迹管理GUI工具依赖安装脚本

set -e

echo "=========================================="
echo "ROS轨迹管理工具 - 依赖安装脚本"
echo "=========================================="
echo ""

# 检查Python版本
echo "[1/5] 检查Python版本..."
python3 --version
python3_version=$(python3 -c 'import sys; print(".".join(map(str, sys.version_info[:2])))')
echo "✓ 使用Python ${python3_version}"
echo ""

# 检查ROS安装
echo "[2/5] 检查ROS环境..."
if ! command -v roscore &> /dev/null; then
    echo "✗ ROS未安装或未在PATH中"
    echo "请先安装ROS: sudo apt-get install ros-noetic-desktop-full"
    exit 1
fi
echo "✓ ROS已安装"
echo ""

# 安装系统依赖
echo "[3/5] 安装系统依赖..."
packages_to_install=()

# 检查PyQt5依赖
if ! dpkg -l | grep -q "^ii  libqt5"; then
    packages_to_install+=("libqt5gui5")
fi

if [ ${#packages_to_install[@]} -gt 0 ]; then
    echo "需要安装系统包: ${packages_to_install[@]}"
    sudo apt-get update -qq
    sudo apt-get install -y -qq "${packages_to_install[@]}"
    echo "✓ 系统依赖已安装"
else
    echo "✓ 系统依赖已满足"
fi
echo ""

# 安装Python包
echo "[4/5] 安装Python包..."
pip_packages=(
    "PyQt5>=5.15.0"
    "evo>=1.12.0"
    "numpy"
    "scipy"
    "matplotlib"
)

for package in "${pip_packages[@]}"; do
    echo "  安装 $package..."
    pip install -q "$package" 2>/dev/null || {
        echo "  重试 $package..."
        pip install --upgrade -q "$package"
    }
done
echo "✓ Python包已安装"
echo ""

# 验证安装
echo "[5/5] 验证安装..."
errors=0

# 检查PyQt5
python3 -c "import PyQt5; print('  ✓ PyQt5 OK')" 2>/dev/null || {
    echo "  ✗ PyQt5 验证失败"
    errors=$((errors + 1))
}

# 检查evo
if command -v evo_traj &> /dev/null; then
    echo "  ✓ evo_traj OK"
else
    echo "  ✗ evo_traj 未找到"
    errors=$((errors + 1))
fi

# 检查rosbag
python3 -c "import rosbag; print('  ✓ rosbag OK')" 2>/dev/null || {
    echo "  ✗ rosbag 验证失败"
    errors=$((errors + 1))
}

echo ""

if [ $errors -eq 0 ]; then
    echo "=========================================="
    echo "✓ 所有依赖安装成功！"
    echo "=========================================="
    echo ""
    echo "现在可以启动GUI："
    echo "  cd $(dirname "$0")"
    echo "  python3 trajectory_manager_advanced.py"
    echo ""
    exit 0
else
    echo "=========================================="
    echo "✗ 安装过程中出现 $errors 个错误"
    echo "=========================================="
    echo ""
    echo "故障排除:"
    echo "1. 检查网络连接"
    echo "2. 更新pip: pip install --upgrade pip"
    echo "3. 查看详细错误日志"
    echo ""
    exit 1
fi
