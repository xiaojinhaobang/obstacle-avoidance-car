#!/usr/bin/env bash
# Operator-started isolated candidate. The MCU watchdog is independent of this process.
if [ "${1:-}" != "--run" ]; then
  echo 'Usage: bash ground_capture_01.sh --run'
  exit 0
fi
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=85
D=/root/navigation_validation/stage0/duplex_candidate
OUT="/home/sunrise/stage1-ground-$(date +%s)"
mkdir "$OUT" || exit 1
pids=()
cleanup() {
  for p in "${pids[@]}"; do
    pkill -TERM -P "$p" 2>/dev/null || true
    kill "$p" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "Evidence: $OUT"
}
trap cleanup EXIT INT TERM
timeout 75s ros2 run robot_localization ekf_node --ros-args --params-file /home/sunrise/ekf_stage1_candidate.yaml >"$OUT/ekf.log" 2>&1 & pids+=("$!")
timeout 75s python3 /home/sunrise/ekf_odom_candidate.py >"$OUT/adapter.log" 2>&1 & pids+=("$!")
timeout 75s python3 "$D/duplex_base_bridge.py" --seconds 65 --clock-timeout 10 --report "$OUT/bridge.json" --ros-args --params-file /home/sunrise/duplex_ground_01.yaml >"$OUT/bridge.log" 2>&1 & pids+=("$!")
timeout 65s python3 /home/sunrise/stage1_manual_observer.py >"$OUT/observer.log" 2>&1 & pids+=("$!")
python3 /home/sunrise/ground_command_01.py --run >"$OUT/command.log" 2>&1
result=$?
echo "command_exit=$result"
if [ "$result" -ne 0 ]; then cat "$OUT/command.log"; exit "$result"; fi
wait "${pids[2]}"
wait "${pids[3]}"
cp /home/sunrise/stage1-manual-series.json "$OUT/series.json"
