#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
OUT=${1:-/home/sunrise/console-run-v48nRQ}
P=$(pgrep -f run_bridge.py | head -1)
echo "bridge_pid=$P nice=$(ps -o ni= -p "$P" 2>/dev/null | tr -d ' ')"
echo "--- procs"
pgrep -af 'run_bridge|async_slam_toolbox|rosbridge_websocket|freeze_service|map_vis_relay' | grep -v pgrep | cut -c1-90
echo "--- rates"
for t in /odom /scan /odometry/filtered /tf; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo none
done
echo "--- bridge state"
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null | head -1 | cut -c1-160
echo "--- map"
timeout 8 ros2 topic echo /map --once --field info 2>/dev/null | grep -E 'width|height'
echo "--- load"
uptime
