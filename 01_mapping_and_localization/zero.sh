#!/bin/bash
# Re-zero localization: drone must be ON the START marks, nose to front wall
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
CFG=${1:-a1_noimu_localization.lua}
LAST=$(ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates | grep -o "trajectory_id=\[[0-9, ]*\]" | grep -o "[0-9]*" | tail -1)
echo "Finishing trajectory $LAST ..."
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: $LAST}" | grep message
ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory "{configuration_directory: '/home/drone/carto', configuration_basename: '$CFG', use_initial_pose: true, initial_pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, relative_to_trajectory_id: 0}" | grep -E "message|trajectory_id"
