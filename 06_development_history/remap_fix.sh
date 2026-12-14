#!/bin/bash
NAME=${1:-newlab1_fixed}; CFG=${2:-a1_imu.lua}; BAG=${3:-/home/drone/maps/newlab1_bag}
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
pkill -f cartographer; pkill -f rplidar; pkill -f mavros; pkill -f scan_fix; pkill -f static_transform; sleep 2
echo "=== Remapping $BAG with range correction -> $NAME ==="
python3 /home/drone/scan_fix.py > ~/scanfix.log 2>&1 &
ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto \
  -configuration_basename $CFG --ros-args -p use_sim_time:=true -r imu:=/mavros/imu/data -r scan:=/scan_fixed > ~/remap.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 \
  --ros-args -p use_sim_time:=true >> ~/remap.log 2>&1 &
sleep 4
ros2 bag play $BAG --clock
sleep 5
~/save_map.sh $NAME
pkill -f cartographer; pkill -f scan_fix; echo "=== Done: $NAME ==="
