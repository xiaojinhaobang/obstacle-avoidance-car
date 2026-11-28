#!/usr/bin/env bash
# Restart only the read-only base bridge inside the console stack.
# Motion stays disabled (enable_motion=false in the copied config).
set -e
export ROS_DOMAIN_ID=221
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash

OUT=${1:-/home/sunrise/console-bridge-$(date +%H%M%S)}
mkdir -p "$OUT"
cp /home/sunrise/console-run-EYELON/bridge_config.yaml "$OUT/bridge_config.yaml"
cd /home/sunrise/console_stack
export PYTHONPATH="/home/sunrise/console_stack:/home/sunrise/short08-PsSgVm:/root/navigation_validation/stage0/duplex_candidate:${PYTHONPATH:-}"
exec python3 run_bridge.py \
  --bridge-dir /home/sunrise/mapping-left-20261126/bridge \
  --report "$OUT/bridge.json" --clock-timeout 30 \
  --ros-args --params-file "$OUT/bridge_config.yaml" >"$OUT/bridge.log" 2>&1
