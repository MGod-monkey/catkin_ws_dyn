#roslaunch px4 fast_racing.launch & sleep 20;
roslaunch ego_planner single_run_in_gazebo.launch & sleep 10;
roslaunch dynamic_predictor predictor_with_fake_detector.launch & sleep 10;
roslaunch px4ctrl run_node.launch & sleep 5;
rosrun rqt_reconfigure rqt_reconfigure & sleep 5;
# python3 shfiles/dyn_state_publisher.py & sleep 2;
roslaunch ego_planner rviz.launch;
