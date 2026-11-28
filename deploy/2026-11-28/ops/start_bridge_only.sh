#!/usr/bin/env bash
set -e
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash
cd /home/sunrise/console_stack
export PYTHONPATH=/home/sunrise/console_stack:/home/sunrise/short08-PsSgVm:${PYTHONPATH:-}
OUT=/home/sunrise/console-run-na4dDg
setsid nohup python3 run_bridge.py \
  --bridge-dir /home/sunrise/mapping-left-20261126/bridge \
  --report "$OUT/bridge_restart.json" --clock-timeout 30 \
  --ros-args --params-file "$OUT/bridge_config.yaml" \
  > "$OUT/bridge_restart.log" 2>&1 < /dev/null &
sleep 9
echo '--- proc'
pgrep -af run_bridge | grep -v pgrep || echo '(not running)'
echo '--- log'
tail -8 "$OUT/bridge_restart.log"
