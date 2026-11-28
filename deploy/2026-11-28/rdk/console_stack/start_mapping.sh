#!/usr/bin/env bash
# Start the read-only SLAM + console backend.
# The lidar is provided by ros-lidar-observer.service; do not start a second
# lidar driver here (UDP 6668 conflict).
#
# Usage: start_mapping.sh [--nav]
#   --nav  also start Nav2 servers + nav_manager (motion stays gated; the
#          bridge keeps enable_motion=false until /nav/enable is accepted).
set -e
WITH_NAV=0
[ "${1:-}" = "--nav" ] && WITH_NAV=1
export ROS_DOMAIN_ID=221
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash

STACK=/home/sunrise/console_stack
cd "$STACK"
export PYTHONPATH="$STACK:/home/sunrise/short08-PsSgVm:/root/navigation_validation/stage0/duplex_candidate:${PYTHONPATH:-}"

OUT=$(mktemp -d /home/sunrise/console-run-XXXXXX)
echo "OUT=$OUT"
pids=()
run() {
  local log=$1
  shift
  "$@" >"$OUT/$log.log" 2>&1 &
  pids+=("$!")
}
cleanup() {
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

BIAS_YAML=${BIAS_YAML:-/home/sunrise/short08-PsSgVm/bias-20261128.yaml}
python3 - "$OUT/bridge_config.yaml" "$BIAS_YAML" <<'PY'
import sys, yaml
from pathlib import Path
cfg = yaml.safe_load(Path(sys.argv[2]).read_text())
p = cfg['stage0_duplex_base_bridge']['ros__parameters']
assert p['enable_motion'] is False
# 1.0 s MCU-status tolerance: DDS/graph stalls on this board caused false
# MCU_CONTROL_STATUS_STALE gate faults. The core max_age_s keeps its 0.5 s
# validation bound; the MCU command lease (0.2 s) is unchanged.
p.update(wheel_limit_mps=.36, angular_limit_radps=.80, mcu_status_timeout_s=1.0,
         max_age_s=5.0, command_timeout_s=.28)
Path(sys.argv[1]).write_text(yaml.safe_dump(cfg))
PY

run bridge python3 run_bridge.py \
  --bridge-dir /home/sunrise/mapping-left-20261126/bridge \
  --report "$OUT/bridge.json" --clock-timeout 30 \
  --ros-args --params-file "$OUT/bridge_config.yaml"
# Keep the serial bridge ahead of CPU-hungry consumers: with load spikes the
# CH340 RX buffer overflows and frames desync (IMU_ACCEL_WITHOUT_METADATA...).
sudo -n renice -n -5 -p "$!" >/dev/null 2>&1 || true
run relay python3 /home/sunrise/short08-PsSgVm/ekf_odom_candidate.py
run ekf /opt/ros/humble/lib/robot_localization/ekf_node \
  --ros-args --params-file /home/sunrise/short08-PsSgVm/ekf_mapping_candidate.yaml
run model /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher \
  --ros-args -r __node:=stage0_model_publisher \
  --params-file /home/sunrise/stage2_robot_state_publisher.yaml

sleep 2
run slam ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false slam_params_file:="$STACK/slam_params.yaml"
sleep 3
ros2 lifecycle set /slam_toolbox configure >/dev/null 2>&1 || true
ros2 lifecycle set /slam_toolbox activate >/dev/null 2>&1 || true

run pose python3 map_pose_relay.py
run mapvis python3 map_vis_relay.py
run rosbridge ros2 launch rosbridge_server rosbridge_websocket_launch.xml
renice -n 10 -p "$!" >/dev/null 2>&1 || true
run freeze python3 freeze_service.py
# Keep the priority policy applied to every node, including the Nav2 set that
# freeze_map.py starts later (nav_manager, AMCL, ...). Single instance via flock.
run prio bash /home/sunrise/console_stack/prio_watch.sh

if [ "$WITH_NAV" = 1 ]; then
  # Give SLAM/EKF a moment to publish TF and the first map before Nav2 starts.
  sleep 3
  run nav ros2 launch "$STACK/nav2_console.launch.py"
fi

echo "STACK READY (nav=$WITH_NAV); logs: $OUT"
wait
