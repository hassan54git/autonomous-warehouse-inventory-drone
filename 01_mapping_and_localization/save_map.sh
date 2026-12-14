#!/bin/bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
NAME=${1:-lab_$(date +%H%M)}
mkdir -p /home/drone/maps
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/home/drone/maps/$NAME.pbstream', include_unfinished_submaps: true}"
ros2 run nav2_map_server map_saver_cli -f /home/drone/maps/$NAME --fmt png --ros-args -p save_map_timeout:=10.0 2>/dev/null || echo "(png: save it from the laptop)"
ls -lh /home/drone/maps/$NAME*
