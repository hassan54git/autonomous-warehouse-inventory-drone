#!/bin/bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=13
G='\e[32mOK  \e[0m'; R='\e[31mFAIL\e[0m'; Y='\e[33mWARN\e[0m'
num(){ awk -v v="$1" -v lo="$2" -v hi="$3" 'BEGIN{exit !(v!="" && v>=lo && v<=hi)}'; }
echo "=== IMU + Pi check (takes ~25 s) ==="
pgrep -f mavros_node >/dev/null && echo -e "$G MAVROS running in /mavros" || echo -e "$R MAVROS not running (or no namespace:=mavros)"
imu=$(timeout 12 ros2 topic hz /mavros/imu/data 2>/dev/null | grep "average rate" | tail -1 | awk '{print $3}')
num "$imu" 40 200 && echo -e "$G IMU rate ${imu} Hz" || echo -e "$R IMU rate '${imu}' Hz (want ~50; load stream-rate params / check MAVROS)"
scan=$(timeout 12 ros2 topic hz /scan 2>/dev/null | grep "average rate" | tail -1 | awk '{print $3}')
num "$scan" 5 15 && echo -e "$G Lidar rate ${scan} Hz" || echo -e "$R Lidar rate '${scan}' Hz (want ~7; is the lidar running?)"
di=$(timeout 6 ros2 topic delay /mavros/imu/data 2>/dev/null | grep "average delay" | tail -1 | awk '{print $3}')
ds=$(timeout 6 ros2 topic delay /scan 2>/dev/null | grep "average delay" | tail -1 | awk '{print $3}')
num "$di" -0.03 0.10 && echo -e "$G IMU timestamp delay ${di} s" || echo -e "$R IMU timestamp delay '${di}' s (clocks out of sync - restart MAVROS)"
num "$ds" -0.03 0.25 && echo -e "$G Lidar timestamp delay ${ds} s" || echo -e "$Y Lidar timestamp delay '${ds}' s"
az=$(timeout 5 ros2 topic echo /mavros/imu/data --once 2>/dev/null | grep -A3 linear_acceleration | grep "z:" | awk '{print $2}')
num "$az" 9.3 10.3 && echo -e "$G Gravity z = ${az} m/s2 (IMU axes correct)" || echo -e "$R Gravity z = '${az}' (want ~9.8 with drone level)"
tf=$(timeout 4 ros2 run tf2_ros tf2_echo base_link laser 2>/dev/null | grep -m1 Translation)
[ -n "$tf" ] && echo -e "$G TF base_link->laser: $tf" || echo -e "$R No base_link->laser TF (start static_transform_publisher)"
if pgrep -f cartographer_node >/dev/null; then
  grep -qE "waiting for data: \(0, imu\)|IMU data too old|out of order" ~/carto.log && echo -e "$R Cartographer complains about IMU data (see ~/carto.log)" || echo -e "$G Cartographer: no IMU complaints"
fi
