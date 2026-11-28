#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd /home/sunrise/console_stack
setsid nohup ros2 launch /home/sunrise/console_stack/nav2_console.launch.py \
  > /home/sunrise/console_stack/nav_restart.log 2>&1 < /dev/null &
sleep 12
echo '--- procs'
pgrep -af 'controller_server|planner_server|bt_navigator|behavior_server|console_stack/nav_manager.py' | grep -v pgrep | cut -c1-80
echo '--- lifecycle'
for n in /controller_server /planner_server /bt_navigator /behavior_server; do
  printf '%s: ' "$n"
  timeout 5 ros2 lifecycle get "$n" 2>/dev/null | head -1
done
echo '--- controller param'
timeout 6 ros2 param get /controller_server FollowPath.use_collision_detection 2>/dev/null
echo '--- nav status'
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null
