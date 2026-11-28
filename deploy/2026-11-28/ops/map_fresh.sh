#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- /map_live header + info"
timeout 10 ros2 topic echo /map_live --once 2>/dev/null | head -22
echo "--- publishers"
timeout 10 ros2 topic info /map -v 2>/dev/null | grep -E 'Publisher count|Node name'
timeout 10 ros2 topic info /map_live -v 2>/dev/null | grep -E 'Publisher count|Node name'
echo "--- current time"
date +%s
