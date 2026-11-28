#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
P=$(pgrep -f run_bridge.py | head -1)
echo "bridge_pid=$P"
if [ -n "$P" ]; then sudo -n renice -n -5 -p "$P" 2>&1; fi
for p in $(pgrep -f rosbridge_websocket); do sudo -n renice -n 10 -p "$p" >/dev/null 2>&1; done
sleep 4
if [ -n "$P" ]; then ps -o pid,ni,pcpu,cmd -p "$P" --no-headers | cut -c1-70; fi
echo '--- rates'
for t in /odom /scan /odometry/filtered; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo none
done
echo '--- bridge status'
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null | head -1
echo '--- load'
uptime
