#!/bin/bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
BAG=$1; CFG=${2:-a1_map_v2.lua}; NAME=${3:-newlab2}
[ -d "$BAG" ] || { echo "Bag not found: $BAG"; exit 1; }
pkill -f rplidar; pkill -f cartographer; pkill -f static_transform_publisher; pkill -f "ros2 bag"; sleep 2
mkdir -p ~/maps
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.10 --frame-id base_link --child-frame-id laser --ros-args -p use_sim_time:=true > ~/remap_tf.log 2>&1 &
ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto -configuration_basename $CFG --ros-args -p use_sim_time:=true -r imu:=/imu_pi > ~/remap_carto.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 > ~/remap_grid.log 2>&1 &
sleep 4
echo "Replaying $BAG with $CFG ..."
ros2 bag play $BAG --clock --topics /scan /imu_pi
echo "Bag finished. Final optimization ..."
sleep 3
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
sleep 10
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/home/drone/maps/$NAME.pbstream', include_unfinished_submaps: true}"
sleep 3
timeout 30 ros2 run nav2_map_server map_saver_cli -f /home/drone/maps/$NAME
pkill -f cartographer; pkill -f static_transform_publisher
ls -la /home/drone/maps/$NAME.*
