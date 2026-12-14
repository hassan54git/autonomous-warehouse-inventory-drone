#!/bin/bash
MODE=${1:-Standard}
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
pkill -f rplidar; pkill -f cartographer; sleep 2
PORT=/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.4:1.0-port0
EXE=$(ros2 pkg executables rplidar_ros | awk '{print $2}' | grep -m1 -E "^rplidar_node$|^rplidar_composition$")
echo "Starting $EXE on $PORT in $MODE mode"
ros2 run rplidar_ros $EXE --ros-args -p serial_port:=$PORT -p serial_baudrate:=115200 \
  -p frame_id:=laser -p angle_compensate:=true -p scan_mode:=$MODE 2>&1 | grep --line-buffered -iE "scan mode|error|fail|support"
