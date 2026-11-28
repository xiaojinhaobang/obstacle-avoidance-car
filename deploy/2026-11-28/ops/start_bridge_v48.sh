#!/usr/bin/env bash
set -e
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash
cd /home/sunrise/console_stack
export PYTHONPATH=/home/sunrise/console_stack:/home/sunrise/short08-PsSgVm:${PYTHONPATH:-}
OUT=/home/sunrise/console-run-v48nRQ
setsid nohup python3 run_bridge.py \
  --bridge-dir /home/sunrise/mapping-left-20261126/bridge \
  --report "$OUT/bridge_restart2.json" --clock-timeout 30 \
  --ros-args --params-file "$OUT/bridge_config.yaml" \
  > "$OUT/bridge_restart2.log" 2>&1 < /dev/null &
sleep 1
P=$(pgrep -f 'run_bridge.py --bridge-dir' | head -1)
if [ -n "$P" ]; then sudo -n renice -n -5 -p "$P" >/dev/null 2>&1 || true; fi
sleep 8
echo "pid=$P nice=$(ps -o ni= -p "$P" 2>/dev/null | tr -d ' ')"
pgrep -af run_bridge | grep -v pgrep || echo '(not running)'
echo '--- log'
tail -6 "$OUT/bridge_restart2.log"
