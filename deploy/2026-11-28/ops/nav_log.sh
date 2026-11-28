#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
OUT=${1:-/home/sunrise/console-run-H1Fdis}
echo "--- freeze.log nav_manager lines"
grep -E 'nav_manager|goal|reverse|safety|enable|blocked' "$OUT/freeze.log" 2>/dev/null | tail -40
echo "--- /nav/status x3 (2s apart)"
for i in 1 2 3; do
  timeout 6 ros2 topic echo /nav/status --once --field data 2>/dev/null
  sleep 2
done
echo "--- bt feedback"
timeout 6 ros2 topic echo /navigate_to_pose/_action/feedback --once 2>/dev/null | head -20
echo "--- controller state"
timeout 6 ros2 topic echo /controller_server/transition_event --once 2>/dev/null | head -20
