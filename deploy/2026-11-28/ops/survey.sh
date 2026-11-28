#!/usr/bin/env bash
echo "--- load"; uptime; nproc
echo "--- ros/system processes (pid ni %cpu cmd)"
ps -eo pid,ni,pcpu,cmd --sort=-pcpu | grep -E 'run_bridge|nav_manager|ekf_node|ekf_odom|amcl|controller_server|planner_server|bt_navigator|behavior_server|map_server|slam_toolbox|rosbridge_websocket|map_vis_relay|map_pose_relay|freeze_service|bluesea|lifecycle' | grep -v grep | cut -c1-110
echo "--- top consumers overall"
ps -eo pid,ni,pcpu,cmd --sort=-pcpu | head -12 | cut -c1-110
echo "--- autostart entries"
ls -1 ~/.config/autostart/ 2>/dev/null
echo "--- update-manager / notifier"
pgrep -af 'update-manager|update-notifier|tumblerd' | grep -v pgrep || echo none
