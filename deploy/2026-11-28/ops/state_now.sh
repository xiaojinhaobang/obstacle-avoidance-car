#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- frozen?"
ls -l /home/sunrise/console_stack/frozen_map.yaml 2>/dev/null
echo "--- freeze log tail"
tail -8 /home/sunrise/console-run-na4dDg/freeze.log 2>/dev/null
echo "--- nav procs"
pgrep -af 'nav_manager|map_server|nav2_amcl/amcl|controller_server|planner_server|bt_navigator' | grep -v pgrep || echo "(no nav stack)"
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null || echo "(no /nav/status)"
echo "--- live params"
for p in reverse_max_count reverse_total_max_m reverse_enabled; do
  echo -n "$p = "
  timeout 5 ros2 param get /nav_manager "$p" 2>/dev/null || echo "(no param)"
done
echo "--- nav log reverse/safety lines"
grep -nE 'reverse|safety stop|goal (accepted|result|cancel)|bridge fault' /home/sunrise/console_stack/nav_after_freeze.log 2>/dev/null | tail -25
