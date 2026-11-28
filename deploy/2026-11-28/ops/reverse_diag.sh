#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
OUT=${1:-/home/sunrise/console-run-H1Fdis}
echo "--- /nav/status (full)"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null
echo "--- nav_manager log tail"
tail -25 "$OUT/nav.log" 2>/dev/null || echo "(no nav.log)"
echo "--- nav params (reverse/guard)"
grep -n -E 'reverse|rear|forward|guard|estop|max_lin|max_ang' /home/sunrise/console_stack/nav2_params.yaml | head -40
