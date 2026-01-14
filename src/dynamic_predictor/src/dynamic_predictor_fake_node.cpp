/*
	FILE: dynamic_predictor_fake_node.cpp
	--------------------------
	Run predictor test node with fake detector
*/
#include <ros/ros.h>
#include <dynamic_predictor/dynamicPredictor.h>
#include <plan_env/grid_map.h>

int main(int argc, char** argv){
	ros::init(argc, argv, "dyanmic_predictor_node");
	ros::NodeHandle nh;
	
	GridMap::Ptr grid_map = std::make_shared<GridMap>();
	grid_map->initMap(nh);

	std::shared_ptr<onboardDetector::fakeDetector> detectorGT;
	detectorGT.reset(new onboardDetector::fakeDetector(nh));

	dynamicPredictor::predictor p (nh);
	p.setDetector(detectorGT);
	p.setMap(grid_map);

	ros::spin();

	return 0;
}