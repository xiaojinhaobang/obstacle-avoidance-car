#!/usr/bin/env bash
set -e
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash
pkill -TERM -f 'console_stack/nav_manager.py' 2>/dev/null || true
sleep 2
pgrep -af 'console_stack/nav_manager.py' | grep -v pgrep || true
cd /home/sunrise/console_stack
setsid nohup python3 /home/sunrise/console_stack/nav_manager.py \
  --ros-args --params-file /home/sunrise/console_stack/nav2_params.yaml \
  > /home/sunrise/console_stack/nav_manager_restart.log 2>&1 < /dev/null &
sleep 6
echo '--- proc'
pgrep -af 'console_stack/nav_manager.py' | grep -v pgrep || echo '(not running)'
echo '--- log'
tail -6 /home/sunrise/console_stack/nav_manager_restart.log
echo '--- status'
timeout 8 ros2 topic echo /nav/status --once --field data 2>/dev/null || echo '(no status yet)'
