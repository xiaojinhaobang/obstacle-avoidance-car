#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once 2>/dev/null | head -20
echo "--- amcl pose"
timeout 8 ros2 topic echo /amcl_pose --once --field pose.pose 2>/dev/null | head -20
echo "--- lifecycle states"
for n in /map_server /amcl /controller_server /planner_server /bt_navigator; do
  echo -n "$n: "
  timeout 5 ros2 lifecycle get "$n" 2>/dev/null | head -1
done
echo "--- bridge"
timeout 8 ros2 topic echo /stage0/status --once 2>/dev/null | head -4
echo "--- cmd_vel publishers"
timeout 8 ros2 topic info /cmd_vel_imu_commissioning -v 2>/dev/null | grep -E 'Publisher count|Node name' | head -4
