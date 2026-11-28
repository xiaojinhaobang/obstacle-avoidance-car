#!/usr/bin/env bash
OUT=${1:?usage: status.sh OUT_DIR}
echo "--- procs"
pgrep -af 'run_bridge|async_slam|map_pose_relay|map_vis_relay|ekf_node|robot_state_publisher|rosbridge|freeze_service|ekf_odom_candidate' | grep -v pgrep
for f in bridge relay slam pose mapvis rosbridge freeze; do
  echo "--- $f"
  tail -6 "$OUT/$f.log" 2>/dev/null || echo "(no log)"
done
