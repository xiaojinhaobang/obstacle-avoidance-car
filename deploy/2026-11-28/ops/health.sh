#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- rates"
for t in /odom /odometry/filtered /scan /tf; do
  echo -n "$t: "
  timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || echo "(no data)"
done
echo "--- bridge status"
timeout 8 ros2 topic echo /stage0/status --once --field data 2>/dev/null
echo "--- bridge procs"
pgrep -af 'run_bridge' | grep -v pgrep || echo "(bridge process gone)"
echo "--- serial"
ls -l /dev/ttyUSB0 2>&1; fuser /dev/ttyUSB0 2>&1 || echo "no owner"
echo "--- dmesg usb (last)"
dmesg 2>/dev/null | tail -20 || echo "(dmesg needs root)"
echo "--- nav status"
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null
