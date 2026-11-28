#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- amcl pose x5 (1s apart)"
for i in 1 2 3 4 5; do
  timeout 5 ros2 topic echo /amcl_pose --once --field pose.pose.position 2>/dev/null | tr '\n' ' '
  echo
  sleep 1
done
echo "--- map->odom transform x3"
for i in 1 2 3; do
  timeout 6 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -m1 Translation
  sleep 1
done
echo "--- map info"
timeout 8 ros2 topic echo /map --once --field info 2>/dev/null | grep -E 'width|height|resolution'
echo "--- costmap size"
timeout 8 ros2 topic echo /global_costmap/costmap --once --field info 2>/dev/null | grep -E 'width|height|resolution'
