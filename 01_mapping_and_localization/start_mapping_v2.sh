#!/bin/bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
NAME=${1:-newlab2}
PORT=/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.4:1.0-port0
pkill -f rplidar; pkill -f cartographer; pkill -f imu_restamp; pkill -f "ros2 bag record"; pkill -f static_transform_publisher; sleep 2

echo "Checking MAVROS IMU ..."
if ! timeout 8 ros2 topic echo --once /mavros/imu/data >/dev/null 2>&1; then
  echo "No /mavros/imu/data -> start MAVROS in the other tab first"; exit 1; fi
echo "IMU OK"

ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.10 --frame-id base_link --child-frame-id laser > ~/tf.log 2>&1 &
python3 ~/imu_restamp.py > ~/restamp.log 2>&1 &

echo "Starting lidar ..."
ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=$PORT frame_id:=laser > ~/lidar.log 2>&1 &
sleep 6
if ! grep -q "current scan mode" ~/lidar.log; then echo "Lidar FAILED:"; cat ~/lidar.log; pkill -f rplidar; exit 1; fi
echo "Lidar OK"

mkdir -p ~/bags; BAG=~/bags/${NAME}_$(date +%H%M)
ros2 bag record -o $BAG /scan /imu_pi /mavros/imu/data /tf_static > ~/bag.log 2>&1 &
echo "Recording bag: $BAG"

ros2 run cartographer_ros cartographer_node -configuration_directory /home/drone/carto -configuration_basename a1_map_v2.lua --ros-args -r imu:=/imu_pi > ~/carto.log 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 > ~/grid.log 2>&1 &
sleep 3
echo "MAPPING RUNNING ($NAME). Ctrl+C here stops everything (bag is saved)."
trap 'pkill -INT -f "ros2 bag record"; sleep 2; pkill -f rplidar; pkill -f cartographer; pkill -f imu_restamp; pkill -f static_transform_publisher; echo "Stopped. Bag: $BAG"; exit 0' INT
wait
