#!/usr/bin/env bash
# Restart the Nav2 navigation side (planner/controller/behavior/BT/nav_manager)
# while keeping map_server, AMCL and the frozen map alive.
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# Disarm first so the bridge does not latch a fault while commands stop.
timeout 5 ros2 topic pub --once /nav/enable std_msgs/Bool "{data: false}" >/dev/null 2>&1
sleep 1
pkill -TERM -f 'nav2_console.launch.py'
sleep 3
# The launch sometimes leaves its ExecuteProcess children behind; explicit
# patterns for the navigation side only (never the localization lifecycle
# manager, which keeps map_server/AMCL alive).
for p in 'nav2_controller/controller_server' \
         'nav2_planner/planner_server' \
         'nav2_behaviors/behavior_server' \
         'nav2_bt_navigator/bt_navigator' \
         'console_stack/nav_manager.py' \
         'lifecycle_manager_navigation'; do
  pkill -TERM -f "$p" 2>/dev/null
done
sleep 2
for p in 'nav2_controller/controller_server' \
         'nav2_planner/planner_server' \
         'nav2_behaviors/behavior_server' \
         'nav2_bt_navigator/bt_navigator' \
         'console_stack/nav_manager.py'; do
  pkill -KILL -f "$p" 2>/dev/null
done
sleep 1
echo '--- leftovers'
pgrep -af 'controller_server|planner_server|bt_navigator|behavior_server|console_stack/nav_manager.py' | grep -v pgrep || echo '(none)'
cd /home/sunrise/console_stack
setsid nohup ros2 launch /home/sunrise/console_stack/nav2_console.launch.py \
  > /home/sunrise/console_stack/nav_restart.log 2>&1 < /dev/null &
sleep 12
echo '--- procs'
pgrep -af 'controller_server|planner_server|bt_navigator|behavior_server|console_stack/nav_manager.py' | grep -v pgrep | cut -c1-90
echo '--- lifecycle'
for n in /controller_server /planner_server /bt_navigator /behavior_server; do
  printf '%s: ' "$n"
  timeout 5 ros2 lifecycle get "$n" 2>/dev/null | head -1
done
echo '--- amcl alive'
pgrep -af 'nav2_amcl/amcl' | grep -v pgrep | cut -c1-70 || echo '(AMCL GONE)'
echo '--- nav status'
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null || echo '(no status yet)'
