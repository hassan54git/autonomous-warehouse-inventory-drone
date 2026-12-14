#!/bin/bash
MAP=${1:-/home/drone/maps/lab2.pbstream}
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
[ -f "$MAP" ] || { echo "Map not found: $MAP"; exit 1; }
pkill -f rplidar; pkill -f cartographer; sleep 1
PORT=/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.4:1.0-port0
[ -z "$PORT" ] && { echo "No lidar on /dev/ttyUSB*"; exit 1; }
echo "Starting lidar on $PORT ..."
ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=$PORT frame_id:=laser > ~/lidar.log 2>&1 &
for i in $(seq 1 15); do grep -q "current scan mode" ~/lidar.log && break; sleep 1; done
grep -q "current scan mode" ~/lidar.log || { echo "Lidar failed, see ~/lidar.log"; pkill -f rplidar; exit 1; }
echo "Lidar OK"
ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto \
  -configuration_basename a1_noimu_localization.lua -load_state_filename "$MAP" -load_frozen_state=true --ros-args -r imu:=/mavros/imu/data > ~/carto.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 >> ~/carto.log 2>&1 &
trap 'pkill -f rplidar; pkill -f cartographer; echo Stopped.; exit 0' INT
echo "Localization running on $MAP. Press Ctrl+C to stop."
wait
