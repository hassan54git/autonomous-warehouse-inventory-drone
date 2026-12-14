#!/bin/bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
# stop anything left over from before
pkill -f rplidar_node; pkill -f cartographer; sleep 2
PORT=/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.4:1.0-port0
if [ -z "$PORT" ]; then echo "No lidar found on USB"; exit 1; fi
echo "Starting lidar on $PORT ..."
ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=$PORT frame_id:=laser > ~/lidar.log 2>&1 &
sleep 6
if ! grep -q "current scan mode" ~/lidar.log; then echo "Lidar FAILED:"; cat ~/lidar.log; pkill -f rplidar_node; exit 1; fi
echo "Lidar OK"
ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto -configuration_basename a1_imu.lua --ros-args -r imu:=/mavros/imu/data > ~/carto.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 > ~/grid.log 2>&1 &
sleep 3
echo "Mapping running. Open RViz on the laptop. Press Ctrl+C here to stop everything."
trap 'pkill -f rplidar_node; pkill -f cartographer; echo "Stopped."; exit 0' INT
wait
