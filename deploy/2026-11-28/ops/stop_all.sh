#!/usr/bin/env bash
# Stop every console/stack process (mapping stack + freeze-launched Nav2).
pats=(
  'start_mapping.sh'
  'run_bridge.py'
  'ekf_odom_candidate.py'
  'robot_localization/ekf_node'
  'robot_state_publisher'
  'online_async_launch.py'
  'async_slam_toolbox_node'
  'map_pose_relay.py'
  'map_vis_relay.py'
  'freeze_service.py'
  'rosbridge'
  'rosapi_node'
  'prio_watch.sh'
  'localization_launch.py'
  'nav2_map_server/map_server'
  'nav2_amcl/amcl'
  'nav2_lifecycle_manager/lifecycle_manager'
  'nav2_console.launch.py'
  'nav2_controller/controller_server'
  'nav2_planner/planner_server'
  'nav2_behaviors/behavior_server'
  'nav2_bt_navigator/bt_navigator'
  'nav_manager.py'
)
for p in "${pats[@]}"; do
  pkill -TERM -f "$p" 2>/dev/null
done
sleep 3
for p in "${pats[@]}"; do
  pkill -KILL -f "$p" 2>/dev/null
done
sleep 1
echo "--- remaining"
pgrep -af 'start_mapping|run_bridge|ekf_node|slam_toolbox|map_pose_relay|map_vis_relay|rosbridge|freeze_service|nav_manager|map_server|amcl|nav2_|controller_server|planner_server|bt_navigator|behavior_server|robot_state_publisher' | grep -v pgrep || echo none
echo "--- serial"
fuser /dev/ttyUSB0 2>/dev/null || echo 'serial free'
