#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null
echo "--- bridge"
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null | head -2
echo "--- cmd_vel publisher + last cmd"
timeout 8 ros2 topic info /cmd_vel_imu_commissioning -v 2>/dev/null | grep -E 'Publisher count|Node name' | head -3
timeout 5 ros2 topic echo /cmd_vel_imu_commissioning --once 2>/dev/null | head -8
echo "--- odom/scan rates"
for t in /odom /odometry/filtered /scan; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo none
done
echo "--- nav_manager restart log"
tail -12 /home/sunrise/console_stack/nav_manager_restart.log
echo "--- nav_after_freeze tail"
tail -12 /home/sunrise/console_stack/nav_after_freeze.log
echo "--- load"
uptime
