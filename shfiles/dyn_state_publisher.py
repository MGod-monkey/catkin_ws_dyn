#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
Gazebo Actor/Model 动态障碍物状态发布器
=====================================

功能描述:
    通过 Gazebo 服务 (/gazebo/get_model_state, /gazebo/get_world_properties) 
    获取仿真世界中动态障碍物（actor 或 model）的位置和速度信息，并发布到 ROS 话题。
    
    支持三种类型的动态障碍物:
    1. Actor - Gazebo world 文件中通过 <actor> 标签定义的动态实体
    2. Model - 通过插件（如 parabolic_motion_plugin）动态生成的球体模型
    3. Person - 动态人物模型，使用长方体表示

发布话题:
    /onboard_detector/states  (obj_state_msgs/ObjectsStates) - 障碍物状态消息，包含位置、速度、加速度
    /states_markers           (visualization_msgs/MarkerArray) - RViz 可视化 Marker
        - 球体/长方体 Marker: 显示障碍物位置和体积
        - 速度箭头: 显示障碍物运动方向和速度大小
        - 文本标注: 显示速度数值

坐标系说明:
    Gazebo 世界坐标系 -> 无人机本地坐标系的转换:
    本发布器会自动将 Gazebo 世界坐标转换为相对于无人机初始位置的坐标。
    转换公式: local_pos = gazebo_pos - drone_offset

动态物体体积:
    - 球体 (sphere/ball): 半径 0.2 米
    - 人物 (person): 0.5 x 0.5 x 1.8 米 (长 x 宽 x 高)

用法:
    # 默认模式：自动发现所有名称包含 "sphere", "actor", "person" 等的模型
    python gazebo_actor_state_publisher.py
    
    # 指定跟踪特定的 actor/model
    python gazebo_actor_state_publisher.py --actors moving_sphere
    python gazebo_actor_state_publisher.py --actors sphere1,sphere2,sphere3 --no-auto-discover
    
    # 自定义参数
    python gazebo_actor_state_publisher.py --radius 0.2 --rate 100 --drone-x -10.0

选项:
    --actors NAMES          Actor/Model 名称列表，用逗号分隔 
                            (默认: 自动发现，若禁用自动发现则默认 moving_sphere)
    --radius RADIUS         小球半径，用于 RViz 可视化 (默认: 0.2 米)
    --person-size X Y Z     人物体积 (默认: 0.5 0.5 1.8 米)
    --rate RATE             发布频率 (默认: 50 Hz)
    --drone-x X             无人机在 Gazebo 中的初始 x 位置 (默认: 0.0)
    --drone-y Y             无人机在 Gazebo 中的初始 y 位置 (默认: 0.0)  
    --drone-z Z             无人机在 Gazebo 中的初始 z 位置 (默认: 0.0)
    --no-auto-discover      禁用自动发现功能，仅跟踪 --actors 指定的目标

自动发现规则:
    默认开启自动发现模式，会自动查找 Gazebo 中所有名称包含以下关键词的模型:
    - "sphere" (球体，如 moving_sphere, dynamic_sphere)
    - "actor"  (动态实体)
    - "ball"   (球)
    - "obstacle" (障碍物)
    - "person" (人物)

速度计算:
    1. 优先使用 Gazebo 服务返回的速度信息
    2. 若 Gazebo 返回速度为零（某些 actor 不返回速度），则通过位置差分计算:
       velocity = (current_pos - last_pos) / dt

示例:
    # 启动默认配置（自动发现所有动态物体）
    python gazebo_actor_state_publisher.py
    
    # 仅跟踪特定的动态球体
    python gazebo_actor_state_publisher.py --actors dynamic_sphere --no-auto-discover
    
    # 跟踪多个目标，包括人物
    python gazebo_actor_state_publisher.py --actors ball_1,person1,obstacle_sphere
    
    # 使用 roslaunch 启动
    rosrun your_package gazebo_actor_state_publisher.py --radius 0.2 --rate 30

依赖:
    - rospy
    - obj_state_msgs (自定义消息包)
    - gazebo_msgs
    - visualization_msgs

作者: Ego Planner Team
版本: 3.0
"""

import rospy
import math
import argparse
from obj_state_msgs.msg import ObjectsStates, State
from std_msgs.msg import Header
from geometry_msgs.msg import Vector3, Point
from visualization_msgs.msg import Marker, MarkerArray

# Gazebo 消息
from gazebo_msgs.srv import GetModelState, GetWorldProperties
from gazebo_msgs.msg import ModelState


def parse_args():
    """
    解析命令行参数
    
    Returns:
        argparse.Namespace: 解析后的参数对象，包含以下属性:
            - actors (str): Actor/Model 名称列表，逗号分隔
            - radius (float): 小球半径（米）
            - rate (int): 发布频率（Hz）
            - drone_x (float): 无人机初始 x 坐标（用于坐标转换）
            - drone_y (float): 无人机初始 y 坐标
            - drone_z (float): 无人机初始 z 坐标
            - auto_discover (bool): 是否启用自动发现功能
    """
    parser = argparse.ArgumentParser(
        description='Gazebo Actor/Model 动态障碍物状态发布器',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
示例:
    python gazebo_actor_state_publisher.py                              # 自动发现所有小球
    python gazebo_actor_state_publisher.py --actors ball1,ball2         # 同时跟踪指定目标和自动发现
    python gazebo_actor_state_publisher.py --actors sphere --no-auto-discover  # 仅跟踪指定目标
        '''
    )
    
    # Actor 名称列表
    parser.add_argument('--actors', type=str, default='',
                        help='Actor/Model 名称列表，用逗号分隔 (默认: 空，使用自动发现)')
    
    # 小球半径
    parser.add_argument('--radius', type=float, default=0.2,
                        help='小球半径，用于 RViz 可视化 (默认: 0.2 米)')
    
    # 人物体积 (长 x 宽 x 高)
    parser.add_argument('--person-size', type=float, nargs=3, default=[0.5, 0.5, 1.8],
                        metavar=('X', 'Y', 'Z'),
                        help='人物体积 [长 宽 高] (默认: 0.5 0.5 1.8 米)')
    
    # 发布频率
    parser.add_argument('--rate', type=int, default=50,
                        help='发布频率 (默认: 50 Hz)')
    
    # 无人机在 Gazebo 中的初始位置（用于坐标偏移）
    parser.add_argument('--drone-x', type=float, default=0.0,
                        help='无人机在 Gazebo 中的初始 x 位置 (默认: 0.0)')
    parser.add_argument('--drone-y', type=float, default=0.0,
                        help='无人机在 Gazebo 中的初始 y 位置 (默认: 0.0)')
    parser.add_argument('--drone-z', type=float, default=0.0,
                        help='无人机在 Gazebo 中的初始 z 位置 (默认: 0.0)')
    
    # 自动发现 actor（默认开启）
    parser.add_argument('--no-auto-discover', action='store_true',
                        help='禁用自动发现功能，仅跟踪 --actors 指定的目标')
    
    # 使用 parse_known_args 来忽略 ROS 参数
    args, _ = parser.parse_known_args()
    
    # 转换为正向逻辑
    args.auto_discover = not args.no_auto_discover
    
    return args


class GazeboActorStatePublisher:
    """
    Gazebo 动态障碍物状态发布器类
    
    通过 Gazebo ROS 服务获取指定模型/actor 的位置和速度信息，
    并将其转换为 ROS 消息发布到相应话题。
    
    Attributes:
        pub: ROS Publisher，发布 ObjectsStates 消息到 /states
        marker_pub: ROS Publisher，发布 MarkerArray 到 /states_markers
        actor_names: 要跟踪的 actor/model 名称列表
        ball_radius: 小球半径（米）
        drone_offset_x/y/z: 无人机初始位置偏移量
    """
    
    # 自动发现时搜索的关键词列表
    DISCOVERY_KEYWORDS = ['sphere', 'ball', 'actor', 'obstacle', 'dynamic', 'person']
    
    def __init__(self, args):
        """
        初始化 Gazebo Actor 状态发布器
        
        Args:
            args: 命令行参数对象，包含 actors, radius, rate, drone_x/y/z, auto_discover
        """
        rospy.init_node('gazebo_actor_state_publisher', anonymous=True)
        
        # 发布器
        self.pub = rospy.Publisher('/onboard_detector/states', ObjectsStates, queue_size=10)
        self.marker_pub = rospy.Publisher('/states_markers', MarkerArray, queue_size=10)
        
        # 参数
        self.ball_radius = args.radius
        self.person_size = args.person_size  # [x, y, z] = [长, 宽, 高]
        self.rate = rospy.Rate(args.rate)
        
        # 无人机在 Gazebo 中的初始位置偏移（用于坐标转换）
        self.drone_offset_x = args.drone_x
        self.drone_offset_y = args.drone_y
        self.drone_offset_z = args.drone_z
        
        # 解析 Actor 名称列表（过滤空字符串）
        if args.actors.strip():
            self.actor_names = [name.strip() for name in args.actors.split(',') if name.strip()]
        else:
            self.actor_names = []
        self.auto_discover = args.auto_discover
        
        # 可视化参数
        self.sphere_marker_scale = self.ball_radius * 2  # 球体直径
        self.velocity_arrow_scale = 0.3
        
        # 历史轨迹参数（每个 actor 单独记录）
        self.trajectory_points = {}  # actor_name -> list of points
        self.max_trajectory_points = 300
        self.trajectory_sample_interval = 3
        self.frame_counter = 0
        
        # 上一帧位置（用于计算速度）
        self.last_positions = {}  # actor_name -> (x, y, z, time)
        
        # 等待 Gazebo 服务
        rospy.loginfo("Waiting for Gazebo services...")
        try:
            rospy.wait_for_service('/gazebo/get_model_state', timeout=10.0)
            rospy.wait_for_service('/gazebo/get_world_properties', timeout=10.0)
            
            self.get_model_state_srv = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
            self.get_world_properties_srv = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)
            
            rospy.loginfo("Gazebo services connected!")
        except rospy.ROSException:
            rospy.logerr("Gazebo services not available! Please start Gazebo first.")
            raise
        
        # 自动发现 actor
        if self.auto_discover:
            self.discover_actors()
        
        rospy.loginfo("=" * 50)
        rospy.loginfo("Gazebo Actor State Publisher started")
        rospy.loginfo("=" * 50)
        rospy.loginfo("Tracking actors: %s", self.actor_names)
        rospy.loginfo("Ball radius: %.2f m", self.ball_radius)
        rospy.loginfo("Person size: %.2f x %.2f x %.2f m", 
                     self.person_size[0], self.person_size[1], self.person_size[2])
        rospy.loginfo("Drone offset: (%.2f, %.2f, %.2f)", 
                     self.drone_offset_x, self.drone_offset_y, self.drone_offset_z)
        rospy.loginfo("Publishing to: /onboard_detector/states, /states_markers")
        rospy.loginfo("=" * 50)
    
    def discover_actors(self):
        """
        自动发现 Gazebo 中所有符合关键词的动态障碍物
        
        搜索 Gazebo 世界中所有模型名称，匹配包含以下关键词的模型:
        - sphere (球体)
        - ball (球)
        - actor (动态实体)
        - obstacle (障碍物)
        - dynamic (动态物体)
        
        发现的模型会与已指定的 actor_names 合并（去重）
        """
        try:
            resp = self.get_world_properties_srv()
            if resp.success:
                discovered = []
                for model_name in resp.model_names:
                    model_lower = model_name.lower()
                    # 检查是否匹配任一关键词
                    for keyword in self.DISCOVERY_KEYWORDS:
                        if keyword in model_lower:
                            discovered.append(model_name)
                            break  # 避免重复添加
                
                if discovered:
                    # 合并手动指定的和自动发现的（去重）
                    existing_set = set(self.actor_names)
                    for name in discovered:
                        if name not in existing_set:
                            self.actor_names.append(name)
                            existing_set.add(name)
                    rospy.loginfo("Auto-discovered models: %s", discovered)
                else:
                    rospy.logwarn("No models matching keywords %s found in Gazebo", 
                                 self.DISCOVERY_KEYWORDS)
        except rospy.ServiceException as e:
            rospy.logwarn("Failed to get world properties: %s", str(e))
    
    def get_actor_state(self, actor_name):
        """获取指定 actor 的状态"""
        try:
            resp = self.get_model_state_srv(model_name=actor_name, relative_entity_name='world')
            
            if resp.success:
                # 位置（减去无人机偏移，转换到无人机坐标系）
                x = resp.pose.position.x - self.drone_offset_x
                y = resp.pose.position.y - self.drone_offset_y
                z = resp.pose.position.z - self.drone_offset_z
                
                # Gazebo 返回的速度
                vx = resp.twist.linear.x
                vy = resp.twist.linear.y
                vz = resp.twist.linear.z
                
                # 如果 Gazebo 返回的速度为零（actor 可能不返回速度），则通过位置差分计算
                current_time = rospy.Time.now()
                if abs(vx) < 0.001 and abs(vy) < 0.001 and abs(vz) < 0.001:
                    if actor_name in self.last_positions:
                        last_x, last_y, last_z, last_time = self.last_positions[actor_name]
                        dt = (current_time - last_time).to_sec()
                        if dt > 0.001:
                            vx = (x - last_x) / dt
                            vy = (y - last_y) / dt
                            vz = (z - last_z) / dt
                
                # 更新上一帧位置
                self.last_positions[actor_name] = (x, y, z, current_time)
                
                return {
                    'x': x, 'y': y, 'z': z,
                    'vx': vx, 'vy': vy, 'vz': vz,
                    'success': True
                }
            else:
                return {'success': False}
                
        except rospy.ServiceException as e:
            rospy.logdebug("Failed to get state for %s: %s", actor_name, str(e))
            return {'success': False}
    
    def publish_state(self):
        """发布所有 actor 的状态"""
        # 记录轨迹采样
        self.frame_counter += 1
        
        # 创建状态消息
        msg = ObjectsStates()
        msg.header = Header()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "world"
        
        # 收集所有 actor 的状态
        actor_states = []
        
        for actor_name in self.actor_names:
            state_data = self.get_actor_state(actor_name)
            
            if state_data['success']:
                # 创建状态
                state = State()
                state.header = Header()
                state.header.stamp = rospy.Time.now()
                state.header.frame_id = "world"
                
                # 尺寸 (根据物体类型设置)
                state.size = Vector3()
                if self.is_person_type(actor_name):
                    # 人物: 长 x 宽 x 高
                    state.size.x = self.person_size[0]
                    state.size.y = self.person_size[1]
                    state.size.z = self.person_size[2]
                else:
                    # 球体: 直径 x 直径 x 直径
                    state.size.x = self.ball_radius * 2
                    state.size.y = self.ball_radius * 2
                    state.size.z = self.ball_radius * 2
                
                # 位置
                state.position = Vector3()
                state.position.x = state_data['x']
                state.position.y = state_data['y']
                state.position.z = state_data['z']
                
                # 速度
                state.velocity = Vector3()
                state.velocity.x = state_data['vx']
                state.velocity.y = state_data['vy']
                state.velocity.z = state_data['vz']
                
                # 加速度（actor 通常是恒速运动，加速度为0）
                state.acceleration = Vector3()
                state.acceleration.x = 0.0
                state.acceleration.y = 0.0
                state.acceleration.z = 0.0
                
                # 位置协方差（Gazebo仿真中为0，表示精确位置）
                state.poscov = Vector3()
                state.poscov.x = 0.0
                state.poscov.y = 0.0
                state.poscov.z = 0.0
                
                msg.states.append(state)
                actor_states.append((actor_name, state_data))
                
                # 记录轨迹点
                if self.frame_counter % self.trajectory_sample_interval == 0:
                    if actor_name not in self.trajectory_points:
                        self.trajectory_points[actor_name] = []
                    
                    self.trajectory_points[actor_name].append({
                        'x': state_data['x'],
                        'y': state_data['y'],
                        'z': state_data['z']
                    })
                    
                    # 限制轨迹点数量
                    if len(self.trajectory_points[actor_name]) > self.max_trajectory_points:
                        self.trajectory_points[actor_name].pop(0)
        
        # 发布状态消息
        if msg.states:
            self.pub.publish(msg)
        
        # 发布 RViz Marker
        self.publish_markers(msg, actor_states)
    
    def is_person_type(self, actor_name):
        """判断actor是否为人物类型"""
        name_lower = actor_name.lower()
        return 'person' in name_lower
    
    def get_marker_params(self, actor_name):
        """
        根据actor类型获取Marker参数
        
        Returns:
            tuple: (marker_type, scale_x, scale_y, scale_z, z_offset)
                - marker_type: Marker.SPHERE 或 Marker.CUBE
                - scale_x/y/z: Marker 尺寸
                - z_offset: 位置z轴偏移（用于让人物底部在地面上）
        """
        if self.is_person_type(actor_name):
            # 人物: 使用长方体，从底部到顶部
            # person_size = [x, y, z] = [长, 宽, 高]
            return (
                Marker.CUBE,
                self.person_size[0],  # x = 长
                self.person_size[1],  # y = 宽
                self.person_size[2],  # z = 高
                0.0  # 人物模型已经以底部为基准，不需要偏移
            )
        else:
            # 球体类型
            return (
                Marker.SPHERE,
                self.sphere_marker_scale,  # x = 直径
                self.sphere_marker_scale,  # y = 直径
                self.sphere_marker_scale,  # z = 直径
                0.0  # 球心位置，不需要偏移
            )
    
    def publish_markers(self, states_msg, actor_states):
        """发布 RViz Marker 用于可视化"""
        marker_array = MarkerArray()
        
        # 定义不同 actor 的颜色
        colors = [
            (1.0, 0.0, 0.0),   # 红色
            (0.0, 1.0, 0.0),   # 绿色
            (0.0, 0.0, 1.0),   # 蓝色
            (1.0, 1.0, 0.0),   # 黄色
            (1.0, 0.0, 1.0),   # 紫色
            (0.0, 1.0, 1.0),   # 青色
            (1.0, 0.5, 0.0),   # 橙色
            (0.5, 0.0, 1.0),   # 紫蓝色
        ]
        
        for i, (actor_name, state_data) in enumerate(actor_states):
            color = colors[i % len(colors)]
            
            # 获取该actor的Marker参数
            marker_type, scale_x, scale_y, scale_z, z_offset = self.get_marker_params(actor_name)
            is_person = self.is_person_type(actor_name)
            
            # ============ 物体形状 Marker (球体或长方体) ============
            shape_marker = Marker()
            shape_marker.header.frame_id = "world"
            shape_marker.header.stamp = rospy.Time.now()
            shape_marker.ns = "obstacles"
            shape_marker.id = i * 5  # ID 0, 5, 10, ...
            shape_marker.type = marker_type
            shape_marker.action = Marker.ADD
            
            # 位置
            shape_marker.pose.position.x = state_data['x']
            shape_marker.pose.position.y = state_data['y']
            # 对于人物，Marker中心在高度的一半处；对于球体，中心就是位置
            if is_person:
                # 人物的位置通常是脚底，Marker中心需要上移半个高度
                shape_marker.pose.position.z = state_data['z'] + scale_z / 2.0
            else:
                shape_marker.pose.position.z = state_data['z'] + z_offset
            shape_marker.pose.orientation.x = 0.0
            shape_marker.pose.orientation.y = 0.0
            shape_marker.pose.orientation.z = 0.0
            shape_marker.pose.orientation.w = 1.0
            
            # 大小 (实际体积)
            shape_marker.scale.x = scale_x
            shape_marker.scale.y = scale_y
            shape_marker.scale.z = scale_z
            
            # 颜色
            shape_marker.color.r = color[0]
            shape_marker.color.g = color[1]
            shape_marker.color.b = color[2]
            # 人物方块更透明，球体稍不透明
            if is_person:
                shape_marker.color.a = 0.5
            else:
                shape_marker.color.a = 0.5
            
            shape_marker.lifetime = rospy.Duration(0.5)
            marker_array.markers.append(shape_marker)
            
            # ============ 速度箭头 Marker ============
            vel_mag = math.sqrt(state_data['vx']**2 + state_data['vy']**2 + state_data['vz']**2)
            if vel_mag > 0.01:
                arrow_marker = Marker()
                arrow_marker.header.frame_id = "world"
                arrow_marker.header.stamp = rospy.Time.now()
                arrow_marker.ns = "velocities"
                arrow_marker.id = i * 5 + 1
                arrow_marker.type = Marker.ARROW
                arrow_marker.action = Marker.ADD
                
                # 设置四元数（即使使用 points 方式也需要）
                arrow_marker.pose.orientation.x = 0.0
                arrow_marker.pose.orientation.y = 0.0
                arrow_marker.pose.orientation.z = 0.0
                arrow_marker.pose.orientation.w = 1.0
                
                # 起点（从物体中心发出）
                start_point = Point()
                start_point.x = state_data['x']
                start_point.y = state_data['y']
                # 人物的箭头从中心高度发出
                if is_person:
                    start_point.z = state_data['z'] + scale_z / 2.0
                else:
                    start_point.z = state_data['z']
                arrow_marker.points.append(start_point)
                
                # 终点
                end_point = Point()
                end_point.x = state_data['x'] + state_data['vx'] * self.velocity_arrow_scale
                end_point.y = state_data['y'] + state_data['vy'] * self.velocity_arrow_scale
                end_point.z = start_point.z + state_data['vz'] * self.velocity_arrow_scale
                arrow_marker.points.append(end_point)
                
                # 大小
                arrow_marker.scale.x = 0.08
                arrow_marker.scale.y = 0.15
                arrow_marker.scale.z = 0.15
                
                # 颜色（绿色）
                arrow_marker.color.r = 0.0
                arrow_marker.color.g = 1.0
                arrow_marker.color.b = 0.0
                arrow_marker.color.a = 0.8
                
                arrow_marker.lifetime = rospy.Duration(0.5)
                marker_array.markers.append(arrow_marker)
            
            # ============ 速度文本 Marker ============
            text_marker = Marker()
            text_marker.header.frame_id = "world"
            text_marker.header.stamp = rospy.Time.now()
            text_marker.ns = "info_text"
            text_marker.id = i * 5 + 2
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            # 位置（在物体上方）
            text_marker.pose.position.x = state_data['x']
            text_marker.pose.position.y = state_data['y']
            # 文本在物体顶部上方
            if is_person:
                text_marker.pose.position.z = state_data['z'] + scale_z + 0.3
            else:
                text_marker.pose.position.z = state_data['z'] + scale_z / 2 + 0.3
            text_marker.pose.orientation.x = 0.0
            text_marker.pose.orientation.y = 0.0
            text_marker.pose.orientation.z = 0.0
            text_marker.pose.orientation.w = 1.0
            
            # 大小（增大文字）
            text_marker.scale.z = 0.25
            
            # 文本内容
            text_marker.text = "v=%.2fm/s" % vel_mag
            
            # 颜色（红色）
            text_marker.color.r = 1.0
            text_marker.color.g = 0.0
            text_marker.color.b = 0.0
            text_marker.color.a = 1.0
            
            text_marker.lifetime = rospy.Duration(0.5)
            marker_array.markers.append(text_marker)
        
        # 发布 Marker 数组
        self.marker_pub.publish(marker_array)
    
    def run(self):
        """主循环"""
        rospy.loginfo("Starting to publish actor states...")
        
        while not rospy.is_shutdown():
            try:
                self.publish_state()
                self.rate.sleep()
                
            except KeyboardInterrupt:
                rospy.loginfo("Publisher stopped by user")
                break
            except Exception as e:
                rospy.logerr("Error in publisher: %s", str(e))
                break


if __name__ == '__main__':
    try:
        args = parse_args()
        publisher = GazeboActorStatePublisher(args)
        publisher.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr("Failed to start Gazebo Actor State Publisher: %s", str(e))
