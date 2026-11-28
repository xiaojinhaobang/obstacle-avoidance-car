#!/usr/bin/env bash
# A check uses the same graph with the bridge's motion gate disabled.
set -e
case "${1:-}" in
    --check|--run|--left-square|--corner|--straight|--turn|--turn-braking|--turn-predictive) mode=$1 ;;
    *) echo 'Usage: bash run_square_mapping.sh --check|--run|--left-square|--corner|--straight|--turn|--turn-braking|--turn-predictive BRIDGE_CONFIG [SIDE_M] [CHECK_SECONDS]' >&2; exit 2 ;;
esac
if [ "$#" -lt 2 ] || [ "$#" -gt 4 ] || { [ "$mode" != --check ] && [ "$#" -gt 3 ]; }; then exit 2; fi
config=$(realpath "$2")
default_side=1.0
if [ "$mode" = --corner ] || [ "$mode" = --straight ]; then default_side=0.40; fi
side_m=${3:-$default_side}
check_seconds=${4:-0}
source /opt/ros/humble/setup.bash
source /root/bluesea2/install/setup.bash
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1
cd -- "$(dirname -- "$0")"

bridge=/root/navigation_validation/stage0/duplex_candidate
lidar=/root/bluesea2/install/bluesea2
out=$(mktemp -d /home/sunrise/square-map-XXXXXX)
echo "Evidence: $out"
cp -- "$config" "$out/bridge_config.yaml"
if [ "$mode" = --turn-braking ] || [ "$mode" = --turn-predictive ]; then
    python3 - "$out/bridge_config.yaml" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding='utf-8') as source:
    params = yaml.safe_load(source)['stage0_duplex_base_bridge']['ros__parameters']
if params.get('enable_motion') is not False or params.get('angular_limit_radps') != .35:
    raise SystemExit('Braking trial requires a disabled motor gate and the original 0.35 rad/s limit')
PY
fi
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$lidar/lib/bluesea2/bluesea2_node" --ros-args --params-file "$lidar/share/bluesea2/params/udp_lidar.yaml" > "$out/lidar.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml > "$out/model.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r __node:=slam_toolbox \
    --params-file slam_candidate.yaml -p use_sim_time:=false -p map_update_interval:=3.0 \
    > "$out/slam.log" 2>&1 & pids+=("$!")
if [ "$mode" = --left-square ]; then
    bridge_seconds=235
    task_timeout=220
else
    bridge_seconds=120
    task_timeout=118
fi
PYTHONPATH="$bridge:$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 run_pwm_capture.py \
    --bridge-dir "$bridge" --encoder-clock --seconds "$bridge_seconds" --clock-timeout 10 \
    --report "$out/bridge.json" --ros-args --params-file "$out/bridge_config.yaml" \
    > "$out/bridge.log" 2>&1 & pids+=("$!")
python3 ekf_odom_candidate.py > "$out/odom_adapter.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/robot_localization/ekf_node --ros-args --params-file ekf_mapping_candidate.yaml \
    > "$out/ekf.log" 2>&1 & pids+=("$!")

motion_args=()
if [ "$mode" != --check ]; then motion_args+=("$mode"); fi
timeout -k 4s "$task_timeout" python3 square_mapping.py "$out" --side-m "$side_m" --check-seconds "$check_seconds" "${motion_args[@]}"
cat "$out/square.json"
