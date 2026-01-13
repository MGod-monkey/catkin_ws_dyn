#!/usr/bin/env python3
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped, Vector3
from obj_state_msgs.msg import ObjectsStates
from visualization_msgs.msg import MarkerArray
from onboard_detector.srv import GetDynamicObstacles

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
        self.latest_ball_tracking = None  # 存储/ball_pose_tracking的数据
        self.latest_dynamic_obstacles = []  # 存储动态障碍物数据
        self.latest_person_pose = None  # 添加变量存储人物模型的最新位置
        self.last_publish_time = rospy.Time.now()
        
        # 创建发布者
        self.person_pose_pub = rospy.Publisher('/dynamic_person/pose_py', PoseStamped, queue_size=10)
        self.sphere_pose_pub = rospy.Publisher('/dynamic_sphere/pose_py', PoseStamped, queue_size=10)
        self.obj_states_pose_pub = rospy.Publisher('/obj_states_pose', PoseStamped, queue_size=10)
        self.ball_tracking_pub = rospy.Publisher('/ball_tracking_pose', PoseStamped, queue_size=10)
        self.dynamic_obstacles_pub = rospy.Publisher('/dynamic_obstacles/pose_py', PoseStamped, queue_size=10)
        
        # 订阅话题
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.model_states_callback)
        rospy.Subscriber('/obj_states', ObjectsStates, self.obj_states_callback)
        rospy.Subscriber('/ball_pose_tracking', PoseStamped, self.ball_tracking_callback)
        rospy.Subscriber('/onboard_detector/dynamic_bboxes', MarkerArray, self.dynamic_bboxes_callback)
        
        # 初始化障碍物服务客户端
        self.dynamic_obstacles_service = None
        rospy.loginfo("等待动态障碍物服务...")
        try:
            rospy.wait_for_service('onboard_detector/getDynamicObstacles', timeout=5.0)
            self.dynamic_obstacles_service = rospy.ServiceProxy('onboard_detector/getDynamicObstacles', GetDynamicObstacles)
            rospy.loginfo("动态障碍物服务连接成功")
        except (rospy.ROSException, rospy.ServiceException) as e:
            rospy.logwarn("无法连接到动态障碍物服务: %s", str(e))
            rospy.logwarn("将仅使用话题获取障碍物信息")
            
        # 设置定时器，以固定频率发布同步的消息
        self.timer = rospy.Timer(rospy.Duration(1.0/self.pub_rate), self.publish_synchronized_data)
        
        rospy.loginfo("Python版动态物体跟踪节点已启动")
        rospy.loginfo("跟踪人模型: %s", self.person_name)
        rospy.loginfo("跟踪小球模型: %s", self.sphere_name)
        rospy.loginfo("同步发布频率: %.1f Hz", self.pub_rate)
        rospy.loginfo("已添加订阅旧代码小球话题: /ball_pose_tracking")
        rospy.loginfo("已添加订阅动态障碍物话题: /onboard_detector/dynamic_bboxes")
    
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
                self.latest_person_pose = person_pose  # 仅保存，不发布
    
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
        
    def ball_tracking_callback(self, msg):
        """处理/ball_pose_tracking话题回调，保存SortRos发布的球位置数据"""
        # 直接保存PoseStamped消息
        self.latest_ball_tracking = msg
        
    def dynamic_bboxes_callback(self, marker_array):
        """处理动态边界框话题回调"""
        # 从MarkerArray中提取障碍物位置数据
        obstacles = []
        
        if not marker_array.markers:
            rospy.logdebug("接收到空的动态边界框消息")
            return
            
        # 遍历所有标记，每12个线段标记表示一个边界框
        current_obstacle = None
        for marker in marker_array.markers:
            if marker.type == marker.LINE_LIST and len(marker.points) >= 2:
                # 获取边界框的中心点（使用第一条线的起点作为参考）
                center_x = 0
                center_y = 0
                center_z = 0
                point_count = 0
                
                # 计算所有点的平均值作为中心
                for point in marker.points:
                    center_x += point.x
                    center_y += point.y
                    center_z += point.z
                    point_count += 1
                
                if point_count > 0:
                    # 创建一个PoseStamped消息存储障碍物位置
                    obstacle_pose = PoseStamped()
                    obstacle_pose.header = marker.header
                    obstacle_pose.pose.position.x = center_x / point_count
                    obstacle_pose.pose.position.y = center_y / point_count
                    obstacle_pose.pose.position.z = center_z / point_count
                    obstacle_pose.pose.orientation.w = 1.0
                    
                    # 将该障碍物添加到障碍物列表
                    obstacles.append(obstacle_pose)
                    rospy.logdebug("检测到动态障碍物: x=%.2f, y=%.2f, z=%.2f", 
                                 obstacle_pose.pose.position.x, 
                                 obstacle_pose.pose.position.y,
                                 obstacle_pose.pose.position.z)
        
        # 更新最新障碍物列表
        if obstacles:
            self.latest_dynamic_obstacles = obstacles
            rospy.logdebug("更新了%d个动态障碍物", len(obstacles))
    
    def get_dynamic_obstacles_from_service(self):
        """通过服务获取动态障碍物"""
        if not self.dynamic_obstacles_service:
            return []
        
        try:
            # 创建服务请求，搜索当前位置10米范围内的障碍物
            current_position = Vector3(0, 0, 0)
            range_value = 10.0  # 搜索10米范围内的障碍物
            
            # 如果有球的位置，以球的位置为中心搜索
            if self.latest_ball_tracking:
                current_position.x = self.latest_ball_tracking.pose.position.x
                current_position.y = self.latest_ball_tracking.pose.position.y
                current_position.z = self.latest_ball_tracking.pose.position.z
            
            # 调用服务
            response = self.dynamic_obstacles_service(current_position, range_value)
            
            obstacles = []
            for i in range(len(response.position)):
                # 创建一个PoseStamped消息存储障碍物位置
                obstacle_pose = PoseStamped()
                obstacle_pose.header.stamp = rospy.Time.now()
                obstacle_pose.header.frame_id = "world"
                obstacle_pose.pose.position.x = response.position[i].x
                obstacle_pose.pose.position.y = response.position[i].y
                obstacle_pose.pose.position.z = response.position[i].z
                obstacle_pose.pose.orientation.w = 1.0
                
                obstacles.append(obstacle_pose)
                rospy.logdebug("服务获取障碍物: x=%.2f, y=%.2f, z=%.2f, vx=%.2f, vy=%.2f", 
                             response.position[i].x, response.position[i].y, response.position[i].z,
                             response.velocity[i].x, response.velocity[i].y)
            
            return obstacles
            
        except rospy.ServiceException as e:
            rospy.logwarn("调用动态障碍物服务失败: %s", str(e))
            return []
    
    def publish_synchronized_data(self, event):
        """以固定频率发布同步的数据"""
        # 获取当前时间戳 - 使用一个精确的时间戳给所有消息
        current_time = rospy.Time.now()
        
        # 发布球位置数据
        if self.latest_sphere_pose:
            self.latest_sphere_pose.header.stamp = current_time
            self.sphere_pose_pub.publish(self.latest_sphere_pose)
        
        # 发布obj_states数据
        if self.latest_obj_state:
            self.latest_obj_state.header.stamp = current_time
            self.obj_states_pose_pub.publish(self.latest_obj_state)
        
        # 发布球跟踪数据
        if self.latest_ball_tracking:
            self.latest_ball_tracking.header.stamp = current_time
            self.ball_tracking_pub.publish(self.latest_ball_tracking)
        
        # 准备障碍物数据
        obstacles_to_publish = []
        if self.latest_dynamic_obstacles:
            obstacles_to_publish = self.latest_dynamic_obstacles
        # else:
        #     # 尝试从服务获取动态障碍物
        #     service_obstacles = self.get_dynamic_obstacles_from_service()
        #     if service_obstacles:
        #         obstacles_to_publish = service_obstacles
        
        # 同时发布人物位置和障碍物位置（确保时间戳完全一致）
        # 只有当两者都有数据时才发布，确保点数一致
        if self.latest_person_pose and obstacles_to_publish:
            # 使用完全相同的时间戳
            exact_time = current_time
            
            # 发布人物位置
            person_msg = PoseStamped()
            person_msg.header.stamp = exact_time
            person_msg.header.frame_id = self.latest_person_pose.header.frame_id
            person_msg.pose = self.latest_person_pose.pose
            self.person_pose_pub.publish(person_msg)
            
            # 发布障碍物位置
            obstacle_msg = PoseStamped()
            obstacle_msg.header.stamp = exact_time  # 使用完全相同的时间戳
            obstacle_msg.header.frame_id = "world"
            obstacle_msg.pose.position.x = obstacles_to_publish[0].pose.position.x
            obstacle_msg.pose.position.y = obstacles_to_publish[0].pose.position.y
            obstacle_msg.pose.position.z = obstacles_to_publish[0].pose.position.z
            obstacle_msg.pose.orientation.w = 1.0
            self.dynamic_obstacles_pub.publish(obstacle_msg)
        
        # 记录日志（限制频率）
        if (current_time - self.last_publish_time).to_sec() >= 1.0:
            self.last_publish_time = current_time
            
            rospy.loginfo("已同步发布位置数据 - 时间戳: %s", current_time.to_sec())
            
            # 打印小球位置
            if self.latest_sphere_pose:
                rospy.loginfo("小球位置 - x: %.2f, y: %.2f, z: %.2f",
                             self.latest_sphere_pose.pose.position.x,
                             self.latest_sphere_pose.pose.position.y,
                             self.latest_sphere_pose.pose.position.z)
            
            # 打印旧代码球位置信息
            if self.latest_ball_tracking:
                rospy.loginfo("Old Track Position - x: %.2f, y: %.2f, z: %.2f",
                             self.latest_ball_tracking.pose.position.x,
                             self.latest_ball_tracking.pose.position.y,
                             self.latest_ball_tracking.pose.position.z)
            
            # 打印新跟踪位置信息
            if self.latest_obj_state:
                rospy.loginfo("New Track Position - x: %.2f, y: %.2f, z: %.2f",
                             self.latest_obj_state.pose.position.x,
                             self.latest_obj_state.pose.position.y,
                             self.latest_obj_state.pose.position.z)
            
            # 打印人物模型和动态障碍物位置信息，便于对比
            if self.latest_person_pose and obstacles_to_publish:
                rospy.loginfo("动态障碍物 - 数量: %d", len(obstacles_to_publish))
                
                # 打印人物模型位置
                rospy.loginfo("模型人物位置 - x: %.2f, y: %.2f, z: %.2f",
                             self.latest_person_pose.pose.position.x,
                             self.latest_person_pose.pose.position.y,
                             self.latest_person_pose.pose.position.z)
                
                # 打印检测到的人物位置（动态障碍物）
                rospy.loginfo("检测人物位置 - x: %.2f, y: %.2f, z: %.2f",
                             obstacles_to_publish[0].pose.position.x,
                             obstacles_to_publish[0].pose.position.y,
                             obstacles_to_publish[0].pose.position.z)

if __name__ == '__main__':
    try:
        tracker = DynamicObjectTracker()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass 