#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
获取Gazebo中动态物体的位置坐标（Python版本）并支持OBJ_STATES转换

该脚本订阅Gazebo模型状态和/obj_states话题
将两个话题的数据同步后以相同频率发布出去，以便进行轨迹评估
"""

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from obj_state_msgs.msg import ObjectsStates

class DynamicObjectTracker:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('dynamic_object_tracker_py', anonymous=True)
        
        # 获取参数，如果没有则使用默认值
        self.person_name = rospy.get_param('~person_name', 'person1_0.5_0.5_1.8')
        self.sphere_name = rospy.get_param('~sphere_name', 'dynamic_sphere')
        self.pub_rate = rospy.get_param('~publish_rate', 30.0)  # 发布频率(Hz)
        
        # 存储最新的消息
        self.latest_sphere_pose = None
        self.latest_obj_state = None
        self.last_publish_time = rospy.Time.now()
        
        # 创建发布者
        self.person_pose_pub = rospy.Publisher('/dynamic_person/pose_py', PoseStamped, queue_size=10)
        self.sphere_pose_pub = rospy.Publisher('/dynamic_sphere/pose_py', PoseStamped, queue_size=10)
        self.obj_states_pose_pub = rospy.Publisher('/obj_states_pose', PoseStamped, queue_size=10)
        
        # 订阅话题
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.model_states_callback)
        rospy.Subscriber('/obj_states', ObjectsStates, self.obj_states_callback)
        
        # 设置定时器，以固定频率发布同步的消息
        self.timer = rospy.Timer(rospy.Duration(1.0/self.pub_rate), self.publish_synchronized_data)
        
        rospy.loginfo("Python版动态物体跟踪节点已启动")
        rospy.loginfo("跟踪人模型: %s", self.person_name)
        rospy.loginfo("跟踪小球模型: %s", self.sphere_name)
        rospy.loginfo("同步发布频率: %.1f Hz", self.pub_rate)
    
    def find_model_index(self, model_names, target_name):
        """查找目标模型的索引"""
        for i, name in enumerate(model_names):
            if target_name in name:
                return i
        return -1
    
    def model_states_callback(self, msg):
        """处理Gazebo模型状态回调，只保存数据不直接发布"""
        sphere_idx = self.find_model_index(msg.name, self.sphere_name)
        
        if sphere_idx >= 0:
            # 创建小球的PoseStamped消息
            sphere_pose = PoseStamped()
            sphere_pose.header.stamp = rospy.Time.now()
            sphere_pose.header.frame_id = "world"
            sphere_pose.pose = msg.pose[sphere_idx]
            self.latest_sphere_pose = sphere_pose
            
            # 同样也可以处理人的位置
            person_idx = self.find_model_index(msg.name, self.person_name)
            if person_idx >= 0:
                person_pose = PoseStamped()
                person_pose.header.stamp = sphere_pose.header.stamp
                person_pose.header.frame_id = "world"
                person_pose.pose = msg.pose[person_idx]
                person_pose.pose.position.z += 0.9  # 调整人模型的高度偏移
                self.person_pose_pub.publish(person_pose)
    
    def obj_states_callback(self, msg):
        """处理/obj_states话题回调，只保存数据不直接发布"""
        if not msg.states:
            return
            
        # 保存最新的obj_state消息
        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        pose_msg.pose.position.x = msg.states[0].position.x
        pose_msg.pose.position.y = msg.states[0].position.y
        pose_msg.pose.position.z = msg.states[0].position.z
        pose_msg.pose.orientation.w = 1.0
        
        self.latest_obj_state = pose_msg
    
    def publish_synchronized_data(self, event):
        """以固定频率发布同步的数据"""
        # 确保两种消息都有数据
        if self.latest_sphere_pose is None or self.latest_obj_state is None:
            return
        
        current_time = rospy.Time.now()
        
        # 使用相同的时间戳
        self.latest_sphere_pose.header.stamp = current_time
        self.latest_obj_state.header.stamp = current_time
        
        # 发布数据
        self.sphere_pose_pub.publish(self.latest_sphere_pose)
        self.obj_states_pose_pub.publish(self.latest_obj_state)
        
        # 记录日志（限制频率）
        if (current_time - self.last_publish_time).to_sec() >= 1.0:
            rospy.loginfo("已同步发布位置数据 - 时间戳: %s", current_time.to_sec())
            rospy.loginfo("小球位置 - x: %.2f, y: %.2f, z: %.2f",
                         self.latest_sphere_pose.pose.position.x,
                         self.latest_sphere_pose.pose.position.y,
                         self.latest_sphere_pose.pose.position.z)
            rospy.loginfo("跟踪位置 - x: %.2f, y: %.2f, z: %.2f",
                         self.latest_obj_state.pose.position.x,
                         self.latest_obj_state.pose.position.y,
                         self.latest_obj_state.pose.position.z)
            self.last_publish_time = current_time

if __name__ == '__main__':
    try:
        tracker = DynamicObjectTracker()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
