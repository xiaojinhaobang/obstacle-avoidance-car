#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- stack pids"
pgrep -af 'run_bridge|async_slam_toolbox|nav_manager|map_server|nav2_amcl/amcl|controller_server|bt_navigator' | grep -v pgrep
echo "--- freeze status"
ls -l /home/sunrise/console_stack/frozen_map.yaml
echo "--- freeze log tail"
tail -6 /home/sunrise/console-run-fSiBvj/freeze.log 2>/dev/null
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null || echo '(no /nav/status -> nav_manager not running/frozen not done)'
echo "--- bridge"
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null | head -1
echo "--- goal_pose publishers/subscribers"
timeout 8 ros2 topic info /goal_pose -v 2>/dev/null | grep -E 'Publisher count|Subscription count|Node name' | head -8
echo "--- rates"
for t in /odom /scan /map; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo none
done
echo "--- load"
uptime
