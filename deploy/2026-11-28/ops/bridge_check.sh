#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- bridge status (one)"
timeout 10 ros2 topic echo /stage0/status --once 2>/dev/null | head -30
echo "--- cmd_vel publishers"
timeout 10 ros2 topic info /cmd_vel_imu_commissioning -v 2>/dev/null | grep -E 'Publisher count|Node name' | head -6
echo "--- slam tail"
tail -4 "$1/slam.log" 2>/dev/null
echo "--- bridge log"
tail -5 "$1/bridge.log" 2>/dev/null
echo "--- map_live info"
timeout 8 ros2 topic echo /map_live --once --field info 2>/dev/null | grep -E 'width|height|resolution'
