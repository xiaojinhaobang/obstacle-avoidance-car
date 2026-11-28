#!/usr/bin/env bash
# Remote read-only stack check. Run: ssh rdkx5 'bash -s' < check_stack.sh
OUT="${1:-/home/sunrise/console-run-IrfFqc}"
echo "--- procs"
pgrep -af 'run_bridge|slam_toolbox|rosbridge|map_vis|freeze_service|robot_state|ekf_node|map_pose' | grep -v pgrep
echo "--- logs ($OUT)"
for f in bridge slam pose mapvis rosbridge freeze; do
  echo "== $f"
  tail -5 "$OUT/$f.log" 2>/dev/null
done
echo "--- ttyUSB0"
fuser -v /dev/ttyUSB0 2>&1 || echo "no owner"
