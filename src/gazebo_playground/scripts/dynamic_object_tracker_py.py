#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ROS 节点：同步采集仿真小球与检测结果位置，并输出多个 PoseStamped 话题。

订阅：
    /gazebo/model_states                      Gazebo 模型真值
    /obj_states                               PIV 估计结果
    /ball_pose_tracking                       旧版追踪节点输出（可选）
    /onboard_detector/dynamic_positions       动态检测位置（CA-KF）
    /onboard_detector/dynamic_positions_vel   动态检测位置（CV-KF，速度模型）

发布：
    /dynamic_sphere/pose_py                   真值小球位姿
    /dynamic_person/pose_py                   真值人模型位姿（Z 轴抬高 0.9 m）
    /obj_states_pose                          PIV 估计的小球位姿
    /ball_tracking_pose                       旧版追踪节点的小球位姿（若存在）
    /dynamic_detector_positions               动态检测位置（CA-KF）
    /dynamic_detector_positions_vel           动态检测位置（CV-KF，速度模型）

copyright: laohanba
"""

from typing import Optional

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from obj_state_msgs.msg import ObjectsStates
from visualization_msgs.msg import MarkerArray


class DynamicObjectTracker:
    """同步发布仿真与检测数据"""

    def __init__(self) -> None:
        rospy.init_node("dynamic_object_tracker_py", anonymous=True)

        # 可配置参数
        self.person_name = rospy.get_param("~person_name", "person1_0.5_0.5_1.8")
        self.sphere_name = rospy.get_param("~sphere_name", "dynamic_sphere")
        self.pub_rate = rospy.get_param("~publish_rate", 30.0)

        # 最近一次数据缓存
        self.latest_sphere_pose: Optional[PoseStamped] = None
        self.latest_person_pose: Optional[PoseStamped] = None
        self.latest_obj_state: Optional[PoseStamped] = None
        self.latest_ball_tracking: Optional[PoseStamped] = None
        self.latest_dynamic_positions: Optional[PoseStamped] = None  # CA-KF 动态检测
        self.latest_dynamic_positions_vel: Optional[PoseStamped] = None  # CV-KF 动态检测
        self.last_log_time = rospy.Time.now()
        self.last_publish_time = rospy.Time.now()

        # 发布者
        self.person_pose_pub = rospy.Publisher(
            "/dynamic_person/pose_py", PoseStamped, queue_size=10
        )
        self.sphere_pose_pub = rospy.Publisher(
            "/dynamic_sphere/pose_py", PoseStamped, queue_size=10
        )
        self.obj_states_pose_pub = rospy.Publisher(
            "/obj_states_pose", PoseStamped, queue_size=10
        )
        self.ball_tracking_pub = rospy.Publisher(
            "/ball_tracking_pose", PoseStamped, queue_size=10
        )
        self.dynamic_positions_pub = rospy.Publisher(
            "/dynamic_detector_positions", PoseStamped, queue_size=10
        )  # CA-KF
        self.dynamic_positions_vel_pub = rospy.Publisher(
            "/dynamic_detector_positions_vel", PoseStamped, queue_size=10
        )  # CV-KF

        # 订阅者
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_callback)
        rospy.Subscriber("/obj_states", ObjectsStates, self.obj_states_callback)
        rospy.Subscriber("/ball_pose_tracking", PoseStamped, self.ball_tracking_callback)
        rospy.Subscriber("/onboard_detector/dynamic_positions", MarkerArray, self.dynamic_positions_callback)  # CA-KF
        rospy.Subscriber("/onboard_detector/dynamic_positions_vel", MarkerArray, self.dynamic_positions_vel_callback)  # CV-KF

        # 定时器按固定频率触发发布
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / max(self.pub_rate, 1e-3)), self.publish_synchronized_data
        )

        # 诊断定时器
        self.diagnostic_timer = rospy.Timer(rospy.Duration(5.0), self.diagnostic_callback)

        rospy.loginfo("=" * 60)
        rospy.loginfo("dynamic_object_tracker_py 已启动")
        rospy.loginfo("=" * 60)
        rospy.loginfo("- person_name: %s", self.person_name)
        rospy.loginfo("- sphere_name: %s", self.sphere_name)
        rospy.loginfo("- publish_rate: %.1f Hz", self.pub_rate)
        rospy.loginfo("=" * 60)
        rospy.loginfo("订阅的话题:")
        rospy.loginfo("  - /gazebo/model_states (ModelStates)")
        rospy.loginfo("  - /obj_states (ObjectsStates)")
        rospy.loginfo("  - /ball_pose_tracking (PoseStamped)")
        rospy.loginfo("  - /onboard_detector/dynamic_positions (MarkerArray) [CA-KF]")
        rospy.loginfo("  - /onboard_detector/dynamic_positions_vel (MarkerArray) [CV-KF]")
        rospy.loginfo("=" * 60)
        rospy.loginfo("发布的话题:")
        rospy.loginfo("  - /dynamic_person/pose_py (PoseStamped)")
        rospy.loginfo("  - /dynamic_sphere/pose_py (PoseStamped)")
        rospy.loginfo("  - /obj_states_pose (PoseStamped)")
        rospy.loginfo("  - /ball_tracking_pose (PoseStamped)")
        rospy.loginfo("  - /dynamic_detector_positions (PoseStamped) [CA-KF]")
        rospy.loginfo("  - /dynamic_detector_positions_vel (PoseStamped) [CV-KF]")
        rospy.loginfo("=" * 60)

    # ------------------------------------------------------------------
    def diagnostic_callback(self, event) -> None:
        """诊断回调，检查各话题的数据接收状态"""
        status = {
            'sphere_pose': bool(self.latest_sphere_pose),
            'obj_state': bool(self.latest_obj_state),
            'ball_tracking': bool(self.latest_ball_tracking),
            'dynamic_positions (CA-KF)': bool(self.latest_dynamic_positions),
            'dynamic_positions_vel (CV-KF)': bool(self.latest_dynamic_positions_vel),
        }

        if not hasattr(self, '_last_status'):
            self._last_status = {}

        # 检查状态是否改变
        if status != self._last_status:
            rospy.loginfo("=" * 60)
            rospy.loginfo("话题数据接收状态:")
            for key, value in status.items():
                rospy.loginfo("  - %s: %s", key, "✓" if value else "✗")
            rospy.loginfo("=" * 60)
            self._last_status = status

    # ------------------------------------------------------------------
    def _find_indices(self, names, keyword):
        return [i for i, name in enumerate(names) if keyword in name]

    def model_states_callback(self, msg: ModelStates) -> None:
        sphere_indices = self._find_indices(msg.name, self.sphere_name)
        if sphere_indices:
            idx = sphere_indices[0]
            sphere_pose = PoseStamped()
            sphere_pose.header.stamp = rospy.Time.now()
            sphere_pose.header.frame_id = "world"
            sphere_pose.pose = msg.pose[idx]
            self.latest_sphere_pose = sphere_pose

        person_indices = self._find_indices(msg.name, self.person_name)
        if person_indices:
            idx = person_indices[0]
            person_pose = PoseStamped()
            stamp = rospy.Time.now()
            person_pose.header.stamp = stamp
            person_pose.header.frame_id = "world"
            person_pose.pose = msg.pose[idx]
            person_pose.pose.position.z += 0.9
            self.latest_person_pose = person_pose
            self.person_pose_pub.publish(person_pose)

    def obj_states_callback(self, msg: ObjectsStates) -> None:
        if not msg.states:
            return
        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        pose_msg.pose.position.x = msg.states[0].position.x
        pose_msg.pose.position.y = msg.states[0].position.y
        pose_msg.pose.position.z = msg.states[0].position.z
        pose_msg.pose.orientation.w = 1.0
        self.latest_obj_state = pose_msg

    def ball_tracking_callback(self, msg: PoseStamped) -> None:
        self.latest_ball_tracking = msg

    def dynamic_positions_callback(self, msg: MarkerArray) -> None:
        """处理 /onboard_detector/dynamic_positions 话题回调 (CA-KF)"""
        if not msg.markers or len(msg.markers) == 0:
            return

        # 取第一个 marker 的位置作为主要的动态检测目标
        marker = msg.markers[0]

        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        pose_msg.pose.position.x = marker.pose.position.x
        pose_msg.pose.position.y = marker.pose.position.y
        pose_msg.pose.position.z = marker.pose.position.z
        pose_msg.pose.orientation.w = 1.0

        self.latest_dynamic_positions = pose_msg

    def dynamic_positions_vel_callback(self, msg: MarkerArray) -> None:
        """处理 /onboard_detector/dynamic_positions_vel 话题回调 (CV-KF)"""
        if not msg.markers or len(msg.markers) == 0:
            return

        # 取第一个 marker 的位置作为主要的动态检测目标
        marker = msg.markers[0]

        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        pose_msg.pose.position.x = marker.pose.position.x
        pose_msg.pose.position.y = marker.pose.position.y
        pose_msg.pose.position.z = marker.pose.position.z
        pose_msg.pose.orientation.w = 1.0

        self.latest_dynamic_positions_vel = pose_msg

    # ------------------------------------------------------------------
    def publish_synchronized_data(self, _event) -> None:
        """以固定频率发布强制同步的数据 - 用于evo轨迹分析"""
        current_time = rospy.Time.now()

        # 检查哪些数据源有效
        has_sphere = self.latest_sphere_pose is not None
        has_obj_state = self.latest_obj_state is not None
        has_ball_tracking = self.latest_ball_tracking is not None
        has_dynamic_positions = self.latest_dynamic_positions is not None
        has_dynamic_positions_vel = self.latest_dynamic_positions_vel is not None

        published_count = 0

        # 发布 sphere 位置
        if has_sphere:
            self.latest_sphere_pose.header.stamp = current_time
            self.sphere_pose_pub.publish(self.latest_sphere_pose)
            published_count += 1

        # 发布 obj_state 位置
        if has_obj_state:
            self.latest_obj_state.header.stamp = current_time
            self.obj_states_pose_pub.publish(self.latest_obj_state)
            published_count += 1

        # 发布 ball_tracking 位置
        if has_ball_tracking:
            self.latest_ball_tracking.header.stamp = current_time
            self.ball_tracking_pub.publish(self.latest_ball_tracking)
            published_count += 1

        # 发布 dynamic_positions (CA-KF)
        if has_dynamic_positions:
            self.latest_dynamic_positions.header.stamp = current_time
            self.dynamic_positions_pub.publish(self.latest_dynamic_positions)
            published_count += 1

        # 发布 dynamic_positions_vel (CV-KF)
        if has_dynamic_positions_vel:
            self.latest_dynamic_positions_vel.header.stamp = current_time
            self.dynamic_positions_vel_pub.publish(self.latest_dynamic_positions_vel)
            published_count += 1

        # 发布 person 位置
        if self.latest_person_pose is not None:
            self.latest_person_pose.header.stamp = current_time
            self.person_pose_pub.publish(self.latest_person_pose)

        # 如果没有任何数据发布，记录警告
        if published_count == 0:
            if (current_time - self.last_publish_time).to_sec() >= 5.0:
                rospy.logwarn("所有数据源都没有数据！请检查话题发布者是否正常运行。")
                self.last_publish_time = current_time

        # 记录日志（限制频率，每秒输出一次）
        if published_count > 0 and (current_time - self.last_log_time).to_sec() >= 1.0:
            self.last_log_time = current_time
            rospy.loginfo("=" * 60)
            rospy.loginfo(
                "【强制同步发布】时间戳: %.6f | 已发布: %d/%d 话题",
                current_time.to_sec(), published_count, 5
            )

            # 小球位置日志（来自Gazebo仿真）
            if has_sphere:
                rospy.loginfo(
                    "✓ [同步] 小球位置 - x: %.2f, y: %.2f, z: %.2f",
                    self.latest_sphere_pose.pose.position.x,
                    self.latest_sphere_pose.pose.position.y,
                    self.latest_sphere_pose.pose.position.z,
                )
            else:
                rospy.loginfo("✗ [跳过] 小球位置 - 无数据")

            # 旧跟踪位置日志（来自/ball_pose_tracking）
            if has_ball_tracking:
                rospy.loginfo(
                    "✓ [同步] Old Track Position - x: %.2f, y: %.2f, z: %.2f",
                    self.latest_ball_tracking.pose.position.x,
                    self.latest_ball_tracking.pose.position.y,
                    self.latest_ball_tracking.pose.position.z,
                )
            else:
                rospy.loginfo("✗ [跳过] Old Track Position - 无数据")

            # 新跟踪位置日志（来自/obj_states）
            if has_obj_state:
                rospy.loginfo(
                    "✓ [同步] New Track Position - x: %.2f, y: %.2f, z: %.2f",
                    self.latest_obj_state.pose.position.x,
                    self.latest_obj_state.pose.position.y,
                    self.latest_obj_state.pose.position.z,
                )
            else:
                rospy.loginfo("✗ [跳过] New Track Position - 无数据")

            # 动态检测位置日志 (CA-KF)
            if has_dynamic_positions:
                rospy.loginfo(
                    "✓ [同步] Dynamic Detector (CA-KF) - x: %.2f, y: %.2f, z: %.2f",
                    self.latest_dynamic_positions.pose.position.x,
                    self.latest_dynamic_positions.pose.position.y,
                    self.latest_dynamic_positions.pose.position.z,
                )
            else:
                rospy.loginfo("✗ [跳过] Dynamic Detector (CA-KF) - 无数据")

            # 动态检测位置日志 (CV-KF)
            if has_dynamic_positions_vel:
                rospy.loginfo(
                    "✓ [同步] Dynamic Detector (CV-KF) - x: %.2f, y: %.2f, z: %.2f",
                    self.latest_dynamic_positions_vel.pose.position.x,
                    self.latest_dynamic_positions_vel.pose.position.y,
                    self.latest_dynamic_positions_vel.pose.position.z,
                )
            else:
                rospy.loginfo("✗ [跳过] Dynamic Detector (CV-KF) - 无数据")

            rospy.loginfo("发布频率: %.1f Hz | 用于EVO轨迹分析", self.pub_rate)
            rospy.loginfo("=" * 60)


def main():
    try:
        DynamicObjectTracker()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
