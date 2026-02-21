#roslaunch px4 fast_racing.launch & sleep 20;
roslaunch px4ctrl run_node.launch & sleep 5;
rosrun rqt_reconfigure rqt_reconfigure & sleep 5;
roslaunch dynamic_predictor predictor_with_fake_detector.launch & sleep 10;
roslaunch fapp_planner rviz.launch & sleep 5;
# 若使用预构建地图，添加参数: use_prebuilt_map:=true prebuilt_map_path:=$(rospack find fapp_planner)/maps/corridor.pcd
roslaunch fapp_planner sim_test.launch use_prebuilt_map:=true prebuilt_map_path:=$(rospack find fapp_planner)/maps/tunnel.pcd;
