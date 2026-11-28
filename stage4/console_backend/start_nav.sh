#!/usr/bin/env bash
# Start the Nav2 console stack on top of an already-running mapping stack
# (bridge, EKF, robot_state_publisher, slam_toolbox, pose relay, rosbridge).
# Motion remains gated: nav_manager starts disarmed and the bridge starts with
# enable_motion=false.
set -e
export ROS_DOMAIN_ID=221
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash

OUT=${1:-/home/sunrise/console-nav-$(date +%H%M%S)}
mkdir -p "$OUT"
echo "NAV OUT=$OUT"
exec ros2 launch /home/sunrise/console_stack/nav2_console.launch.py >"$OUT/nav2.log" 2>&1
