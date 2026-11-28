#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- nodes"
timeout 10 ros2 node list 2>/dev/null
echo "--- topics"
timeout 10 ros2 topic list 2>/dev/null | grep -E '^/(map|scan|odom|tf|amcl|imu|freeze|map_live|odometry)'
echo "--- hz"
for t in /scan /odom /odometry/filtered /tf; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo "(no data)"
done
echo "--- map info"
timeout 10 ros2 topic echo /map --once --field info 2>/dev/null | head -12
echo "--- tf map->base"
timeout 10 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -m2 -E 'Translation|Rotation' || echo "(no map->base_link)"
