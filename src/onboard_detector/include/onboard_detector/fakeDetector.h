/*
	FILE: fakeDetector.h
	---------------------
	fake dynamic obtacle detector for gazebo simulation
*/
#ifndef FAKEDETECTOR_H
#define FAKEDETECTOR_H
#include <ros/ros.h>
#include <Eigen/Eigen>
#include <onboard_detector/utils.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <gazebo_msgs/ModelStates.h>
#include <visualization_msgs/MarkerArray.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <onboard_detector/GetDynamicObstacles.h>
#include <obj_state_msgs/ObjectsStates.h>
#include <obj_state_msgs/State.h>
#include <thread>
#include <mutex>
#include <deque>

using std::cout; using std::endl;

namespace onboardDetector{
	class fakeDetector{
	private:
		ros::NodeHandle nh_;
		ros::Timer obstaclePubTimer_;
		ros::Timer visTimer_;
		ros::Timer histTimer_;
		ros::Subscriber gazeboSub_;
		ros::Subscriber mocapSub_;
		ros::Publisher visPub_; // publish bounding box
		ros::Publisher historyTrajPub_; //publish obstacle history
		ros::Publisher statesPub_; // publish obj_state_msgs/ObjectsStates
		ros::Publisher statesMarkerPub_; // publish visualization_msgs/MarkerArray for RViz
		ros::Subscriber odomSub_;
		ros::ServiceServer getDynamicObstacleServer_;

		bool useMocap_;
		std::vector<double> obstacleSize_;
		int histSize_;
		std::vector<std::string> targetObstacle_;
		std::vector<int> targetIndex_;
		bool firstTime_;
		std::vector<onboardDetector::box3D> obstacleMsg_;
		std::vector<onboardDetector::box3D> lastObVec_;
		std::vector<ros::Time> lastTimeVec_;
		std::vector<std::vector<double>> lastTimeVel_;
		std::vector<std::vector<double>> lastTimeAcc_;
		std::vector<std::deque<onboardDetector::box3D>> obstacleHist_;
		std::vector<std::string> targetNames_; // 存储目标障碍物名称，用于类型判断

		// visualization:
		nav_msgs::Odometry odom_;
		double colorDistance_;
		bool filterMarkersByRange_; // 是否只在 RViz 中显示视野范围内的障碍物
		visualization_msgs::MarkerArray visMsg_;

	public:
		fakeDetector(const ros::NodeHandle& nh);

		bool getDynamicObstacles(onboard_detector::GetDynamicObstacles::Request& req, 
								 onboard_detector::GetDynamicObstacles::Response& res);

		void visCB(const ros::TimerEvent&);
		void stateCB(const gazebo_msgs::ModelStatesConstPtr& allStates);
		void posCB(const nav_msgs::PathConstPtr& obPoses);
		void odomCB(const nav_msgs::OdometryConstPtr& odom);
		void histCB(const ros::TimerEvent&);
		std::vector<int>& findTargetIndex(const std::vector<std::string>& modelNames);
		void updateVisMsg();
		void publishObstacles();
		void publishVisualization();
		void publishHistoryTraj();
		void publishStates(); // 发布 obj_state_msgs/ObjectsStates 消息
		void publishStatesMarkers(); // 发布 visualization_msgs/MarkerArray 用于 RViz 可视化
		bool isPersonType(const std::string& name); // 判断是否为人物类型
		bool isObstacleInSensorRange(const onboardDetector::box3D& ob, double fov);
		void getObstacles(std::vector<onboardDetector::box3D>& obstacles, const Eigen::Vector3d &robotSize = Eigen::Vector3d(0.0,0.0,0.0));
		void getObstaclesInSensorRange(double fov, std::vector<onboardDetector::box3D>& obstacles, const Eigen::Vector3d &robotSize = Eigen::Vector3d(0.0,0.0,0.0));
		void getDynamicObstaclesHist(std::vector<std::vector<Eigen::Vector3d>>& posHist, std::vector<std::vector<Eigen::Vector3d>>& velHist, std::vector<std::vector<Eigen::Vector3d>>& accHist, std::vector<std::vector<Eigen::Vector3d>>& sizeHist, const Eigen::Vector3d &robotSize = Eigen::Vector3d(0.0,0.0,0.0));
	};
}

#endif