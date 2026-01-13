#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS兼容性检查脚本
检查ROS环境和get_topic_list()的返回格式
"""

import sys
import os

def check_ros_version():
    """检查ROS版本"""
    try:
        import rospy
        print("✓ ROS Python API 已安装")
        return True
    except ImportError:
        print("✗ ROS Python API 未安装")
        return False

def check_topic_list_format():
    """检查 get_topic_list() 的返回格式"""
    try:
        from rostopic import get_topic_list
        
        print("\n检查 get_topic_list() 返回格式...")
        
        # 初始化ROS节点（如果还没初始化）
        import rospy
        try:
            rospy.init_node('compatibility_check', anonymous=True)
        except:
            pass
        
        # 获取话题列表
        topics = get_topic_list()
        
        if not topics:
            print("⚠ 未检测到任何话题")
            print("  提示: 确保ROS Master正在运行")
            return False
        
        print(f"✓ 检测到 {len(topics)} 个话题")
        
        # 检查返回格式
        first_topic = topics[0]
        print(f"\n第一个话题的格式: {type(first_topic)}")
        print(f"内容: {first_topic}")
        
        if isinstance(first_topic, (list, tuple)):
            print(f"✓ 返回格式为列表/元组，长度: {len(first_topic)}")
            if len(first_topic) >= 2:
                print(f"  [0] 话题名称: {first_topic[0]}")
                print(f"  [1] 消息类型: {first_topic[1]}")
                if len(first_topic) > 2:
                    print(f"  [2] 其他数据: {first_topic[2]}")
            return True
        else:
            print(f"⚠ 返回格式未知: {type(first_topic)}")
            return False
            
    except Exception as e:
        print(f"✗ 获取话题列表失败: {str(e)}")
        import traceback
        traceback.print_exc()
        return False

def check_pyqt5():
    """检查PyQt5安装"""
    try:
        from PyQt5.QtWidgets import QApplication
        print("✓ PyQt5 已安装")
        return True
    except ImportError:
        print("✗ PyQt5 未安装")
        return False

def check_evo():
    """检查evo_traj"""
    try:
        import subprocess
        result = subprocess.run(['evo_traj', '--version'], capture_output=True, text=True)
        if result.returncode == 0:
            print(f"✓ evo_traj 已安装")
            print(f"  版本: {result.stdout.strip()}")
            return True
        else:
            print("✗ evo_traj 命令未响应")
            return False
    except FileNotFoundError:
        print("✗ evo_traj 未安装或未在PATH中")
        return False

def main():
    """主程序"""
    print("=" * 50)
    print("ROS 轨迹管理工具 - 兼容性检查")
    print("=" * 50)
    
    print("\n[1/5] 检查 ROS 版本...")
    ros_ok = check_ros_version()
    
    print("\n[2/5] 检查 get_topic_list() 格式...")
    topic_ok = check_topic_list_format()
    
    print("\n[3/5] 检查 PyQt5...")
    pyqt_ok = check_pyqt5()
    
    print("\n[4/5] 检查 evo_traj...")
    evo_ok = check_evo()
    
    print("\n" + "=" * 50)
    print("检查结果汇总:")
    print("=" * 50)
    print(f"ROS 环境:       {'✓ OK' if ros_ok else '✗ FAIL'}")
    print(f"话题列表格式:   {'✓ OK' if topic_ok else '⚠ WARNING'}")
    print(f"PyQt5:         {'✓ OK' if pyqt_ok else '✗ FAIL'}")
    print(f"evo_traj:      {'✓ OK' if evo_ok else '✗ FAIL'}")
    
    if ros_ok and topic_ok and pyqt_ok:
        print("\n✓ 所有检查通过，可以启动GUI")
        return 0
    else:
        print("\n✗ 存在问题，请参考上面的错误信息")
        return 1

if __name__ == '__main__':
    sys.exit(main())
