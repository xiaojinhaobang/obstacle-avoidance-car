#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- frozen map time"
ls -l /home/sunrise/console_stack/frozen_map.yaml
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null
echo "--- amcl pose x6 (1s apart)"
for i in 1 2 3 4 5 6; do
  timeout 5 ros2 topic echo /amcl_pose --once --field pose 2>/dev/null | tr '\n' ' ' | cut -c1-260
  echo
  sleep 1
done
echo "--- filtered odom"
timeout 6 ros2 topic echo /odometry/filtered --once --field pose.pose.position 2>/dev/null
echo "--- map->odom x3"
for i in 1 2 3; do
  timeout 6 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -m1 -A0 'Translation'
  sleep 1
done
echo "--- amcl config in use"
timeout 5 ros2 param get /amcl update_min_d 2>/dev/null
timeout 5 ros2 param get /amcl update_min_a 2>/dev/null
echo "--- load"
uptime
