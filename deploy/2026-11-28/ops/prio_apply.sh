#!/usr/bin/env bash
setsid nohup bash /home/sunrise/console_stack/prio_watch.sh >/dev/null 2>&1 < /dev/null &
sleep 7
echo '--- pid / nice / cmd'
ps -eo pid,ni,pcpu,cmd --sort=-pcpu | grep -E 'run_bridge|nav_manager|ekf_node|ekf_odom|amcl|slam_toolbox|rosbridge_websocket|rosapi|map_vis_relay|map_pose_relay|controller_server|planner_server|bt_navigator' | grep -v grep | cut -c1-100
echo '--- load'
uptime
