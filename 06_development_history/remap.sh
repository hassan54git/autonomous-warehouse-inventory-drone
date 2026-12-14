#!/bin/bash
CFG=${1:-a1_imu.lua}; NAME=${2:-remap_$(date +%H%M)}; BAG=${3:-/home/drone/maps/newlab1_bag}
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
pkill -f cartographer; pkill -f rplidar; pkill -f mavros; pkill -f static_transform; sleep 2
echo "=== Remapping $BAG with $CFG -> $NAME ==="
ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto \
  -configuration_basename $CFG --ros-args -p use_sim_time:=true -r imu:=/mavros/imu/data > ~/remap.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 \
  --ros-args -p use_sim_time:=true >> ~/remap.log 2>&1 &
sleep 4
ros2 bag play $BAG --clock
sleep 5
~/save_map.sh $NAME
pkill -f cartographer; echo "=== Done: $NAME ==="
