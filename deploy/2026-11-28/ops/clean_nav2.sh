#!/usr/bin/env bash
# Kill every Nav2 navigation-side process by executable path (not lifecycle
# managers, which are shared with localization).
pats=(
  'nav2_controller/controller_server'
  'nav2_planner/planner_server'
  'nav2_behaviors/behavior_server'
  'nav2_bt_navigator/bt_navigator'
  'console_stack/nav_manager.py'
  'nav2_console.launch.py'
  'lifecycle_manager_navigation'
)
for p in "${pats[@]}"; do pkill -TERM -f "$p" 2>/dev/null; done
sleep 3
for p in "${pats[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
sleep 1
echo '--- remaining nav nodes'
pgrep -af 'controller_server|planner_server|behavior_server|bt_navigator|console_stack/nav_manager.py' | grep -v pgrep || echo '(none)'
echo '--- amcl/map_server still there'
pgrep -af 'nav2_amcl/amcl|nav2_map_server/map_server' | grep -v pgrep | cut -c1-70 || echo '(MISSING)'
echo '--- lifecycle managers'
pgrep -af 'nav2_lifecycle_manager/lifecycle_manager' | grep -v pgrep | cut -c1-90
