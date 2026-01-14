/*
	FILE: dynamic_predictor_node.cpp
	--------------------------
	Run predictor test node
*/
#include <ros/ros.h>
#include <dynamic_predictor/dynamicPredictor.h>
#include <plan_env/grid_map.h>

int main(int argc, char** argv){
	ros::init(argc, argv, "dyanmic_predictor_node");
	ros::NodeHandle nh;

	GridMap::Ptr grid_map = std::make_shared<GridMap>();
	grid_map->initMap(nh);

	std::shared_ptr<onboardDetector::dynamicDetector> detector;
	detector.reset(new onboardDetector::dynamicDetector(nh));

	dynamicPredictor::predictor p (nh);
	p.setDetector(detector);
	p.setMap(grid_map);

	ros::spin();

	return 0;
}