#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- load / mem"
uptime; free -m | head -2
echo "--- bridge proc"
pgrep -af 'run_bridge' | grep -v pgrep || echo "(bridge gone)"
echo "--- bridge status"
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null
echo "--- rates"
for t in /scan /odom /odometry/filtered; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo "(no data)"
done
echo "--- dmesg tail (usb)"
dmesg 2>/dev/null | tail -5
echo "--- nav log window around fault"
grep -nE '17958636[34][0-9]' /home/sunrise/console_stack/nav_after_freeze.log | sed -n '1,40p'
