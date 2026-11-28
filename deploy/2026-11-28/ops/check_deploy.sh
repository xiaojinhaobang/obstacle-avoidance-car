#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo "--- md5"
md5sum /home/sunrise/console_stack/nav_manager.py /home/sunrise/console_stack/nav2_params.yaml
echo "--- live params"
for p in reverse_enabled reverse_trigger_m rear_min_m forward_stop_m reverse_max_count reverse_total_max_m; do
  echo -n "$p = "
  timeout 5 ros2 param get /nav_manager "$p" 2>/dev/null
done
echo "--- reverse mentions anywhere"
grep -rn 'reverse recovery' /home/sunrise/console_stack/*.log /home/sunrise/console-run-*/freeze.log 2>/dev/null | tail -5
