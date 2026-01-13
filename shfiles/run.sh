# roslaunch mavros px4.launch & sleep 10;
roslaunch fapp_planner sim_test.launch & sleep 10;
roslaunch px4ctrl run_node.launch & sleep 10;
rosrun rqt_reconfigure rqt_reconfigure & sleep 10;
roslaunch fapp_planner rviz.launch;
wait;

