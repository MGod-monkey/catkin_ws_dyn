#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
环境诊断脚本 - 检查所有依赖和ROS环境
"""

import sys
import os
import subprocess
from pathlib import Path

def print_header(title):
    print("\n" + "="*60)
    print(f"  {title}")
    print("="*60)

def check_python():
    """检查Python版本"""
    print_header("Python 环境")
    print(f"Python 版本: {sys.version}")
    print(f"Python 可执行文件: {sys.executable}")
    return True

def check_pyqt5():
    """检查PyQt5"""
    print_header("PyQt5 检查")
    try:
        import PyQt5
        print(f"✓ PyQt5 已安装")
        print(f"  版本: {PyQt5.__version__}")
        print(f"  路径: {PyQt5.__file__}")
        
        from PyQt5.QtCore import QT_VERSION_STR
        print(f"  Qt 版本: {QT_VERSION_STR}")
        return True
    except ImportError as e:
        print(f"✗ PyQt5 导入失败: {e}")
        print("\n  尝试修复:")
        print("  pip install --upgrade PyQt5")
        return False

def check_evo():
    """检查evo"""
    print_header("EVO 检查")
    try:
        import evo
        print(f"✓ evo 已安装")
        print(f"  路径: {evo.__file__}")
        
        # 检查evo_traj命令
        result = subprocess.run(['evo_traj', '--version'], 
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print(f"✓ evo_traj 可执行")
            print(f"  {result.stdout.strip()}")
        else:
            print(f"⚠ evo_traj 命令失败")
            
        return True
    except ImportError as e:
        print(f"✗ evo 导入失败: {e}")
        print("\n  尝试修复:")
        print("  pip install --upgrade evo")
        return False
    except FileNotFoundError:
        print(f"⚠ evo_traj 命令未找到")
        return False

def check_rospy():
    """检查rospy"""
    print_header("ROS 检查")
    try:
        import rospy
        print(f"✓ rospy 已安装")
        print(f"  路径: {rospy.__file__}")
        return True
    except ImportError as e:
        print(f"✗ rospy 导入失败: {e}")
        return False

def check_ros_environment():
    """检查ROS环境变量"""
    print_header("ROS 环境变量")
    
    env_vars = {
        'ROS_DISTRO': '发行版',
        'ROS_MASTER_URI': 'Master地址',
        'ROS_PACKAGE_PATH': '包路径',
        'ROS_HOSTNAME': '主机名',
    }
    
    all_set = True
    for var, desc in env_vars.items():
        value = os.environ.get(var, '未设置')
        if value == '未设置':
            print(f"⚠ {var} ({desc}): {value}")
            all_set = False
        else:
            print(f"✓ {var} ({desc}): {value}")
    
    return all_set

def check_ros_master():
    """检查ROS Master是否运行"""
    print_header("ROS Master 检查")
    
    # 检查进程
    result = subprocess.run(['pgrep', '-af', 'roscore|rosmaster'],
                          capture_output=True, text=True)
    if result.stdout:
        print("✓ ROS Master 正在运行:")
        for line in result.stdout.strip().split('\n'):
            print(f"  {line}")
        return True
    else:
        print("✗ ROS Master 未运行")
        print("\n  启动方法:")
        print("  1. 在新终端运行: roscore")
        print("  2. 或使用启动脚本: ./start_gui.sh")
        return False

def check_rosbag():
    """检查rosbag"""
    print_header("rosbag 检查")
    try:
        import rosbag
        print(f"✓ rosbag 已安装")
        print(f"  路径: {rosbag.__file__}")
        
        # 检查rosbag命令
        result = subprocess.run(['rosbag', 'info', '--help'],
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print(f"✓ rosbag 命令可用")
        else:
            print(f"⚠ rosbag 命令测试失败")
            
        return True
    except ImportError as e:
        print(f"✗ rosbag 导入失败: {e}")
        print("\n  尝试修复:")
        print("  sudo apt-get install ros-noetic-rosbag")
        return False
    except FileNotFoundError:
        print(f"✗ rosbag 命令未找到")
        return False

def check_workspace():
    """检查工作空间"""
    print_header("工作空间检查")
    
    ws_path = Path.home() / "catkin_ws_dyn"
    scripts_path = ws_path / "src" / "gazebo_playground" / "scripts"
    
    print(f"工作空间路径: {ws_path}")
    print(f"  存在: {'✓' if ws_path.exists() else '✗'}")
    
    print(f"\n脚本目录: {scripts_path}")
    print(f"  存在: {'✓' if scripts_path.exists() else '✗'}")
    
    if scripts_path.exists():
        print(f"\n  包含的脚本:")
        for py_file in sorted(scripts_path.glob("*.py")):
            print(f"    - {py_file.name}")
    
    return ws_path.exists() and scripts_path.exists()

def check_topics():
    """检查可用的ROS话题"""
    print_header("ROS 话题检查")
    
    try:
        from rostopic import get_topic_list
        topics = get_topic_list()
        
        if not topics:
            print("⚠ 未检测到话题")
            print("\n  确保以下条件:")
            print("  1. ROS Master 正在运行")
            print("  2. 跟踪节点已启动")
            print("  3. Gazebo 仿真正在运行")
            return False
        
        print(f"✓ 检测到 {len(topics)} 个话题:\n")
        
        # 处理不同的返回格式
        for idx, topic_info in enumerate(sorted(topics)[:10]):
            try:
                if isinstance(topic_info, (list, tuple)):
                    if len(topic_info) >= 2:
                        topic, msg_type = topic_info[0], topic_info[1]
                    else:
                        topic = str(topic_info)
                        msg_type = "unknown"
                else:
                    topic = str(topic_info)
                    msg_type = "unknown"
                    
                print(f"  {idx+1}. {topic} ({msg_type})")
            except Exception as e:
                print(f"  {idx+1}. {topic_info} (解析错误: {e})")
        
        if len(topics) > 10:
            print(f"  ... 还有 {len(topics) - 10} 个话题")
        
        return True
    except Exception as e:
        print(f"✗ 获取话题列表失败: {e}")
        print("\n  可能原因:")
        print("  1. ROS Master 未运行")
        print("  2. ROS 环境未加载")
        print("  3. rospy 不可用")
        return False

def main():
    """主诊断函数"""
    print("\n")
    print("╔" + "="*58 + "╗")
    print("║" + " "*10 + "ROS 轨迹管理工具 - 环境诊断" + " "*15 + "║")
    print("╚" + "="*58 + "╝")
    
    results = {}
    
    # 执行所有检查
    results['python'] = check_python()
    results['pyqt5'] = check_pyqt5()
    results['evo'] = check_evo()
    results['rospy'] = check_rospy()
    results['ros_env'] = check_ros_environment()
    results['ros_master'] = check_ros_master()
    results['rosbag'] = check_rosbag()
    results['workspace'] = check_workspace()
    results['topics'] = check_topics()
    
    # 总结
    print_header("诊断总结")
    
    critical = ['pyqt5', 'rospy', 'ros_master', 'workspace']
    passed = sum(1 for v in results.values() if v)
    total = len(results)
    
    print(f"\n检查结果: {passed}/{total} 通过\n")
    
    for check, result in results.items():
        status = "✓ 通过" if result else "✗ 失败"
        print(f"  {status}: {check}")
    
    # 检查关键项
    critical_issues = [k for k in critical if not results.get(k, False)]
    
    if critical_issues:
        print("\n" + "="*60)
        print("⚠ 发现关键问题，需要修复:")
        print("="*60)
        for issue in critical_issues:
            print(f"\n❌ {issue.upper()}")
            
            if issue == 'pyqt5':
                print("  解决方案:")
                print("  1. pip install --upgrade PyQt5")
                print("  2. 或: sudo apt-get install python3-pyqt5")
                
            elif issue == 'rospy':
                print("  解决方案:")
                print("  1. 确保ROS已安装: sudo apt-get install ros-noetic-desktop-full")
                print("  2. 加载ROS环境: source /opt/ros/noetic/setup.bash")
                
            elif issue == 'ros_master':
                print("  解决方案:")
                print("  1. 在新终端运行: roscore")
                print("  2. 等待2-3秒启动")
                print("  3. 然后运行GUI")
                
            elif issue == 'workspace':
                print("  解决方案:")
                print("  1. 确保在正确的工作空间目录")
                print("  2. 检查路径: ~/catkin_ws_dyn/src/gazebo_playground/")
        
        return 1
    else:
        print("\n" + "="*60)
        print("✓ 所有检查通过！")
        print("="*60)
        print("\n现在可以启动GUI:")
        print("  cd ~/catkin_ws_dyn/src/gazebo_playground/scripts")
        print("  python3 trajectory_manager_advanced.py")
        print("\n或使用启动脚本:")
        print("  ./start_gui.sh")
        return 0

if __name__ == '__main__':
    sys.exit(main())





