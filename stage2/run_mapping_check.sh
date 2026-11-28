#!/usr/bin/env bash
# Isolated, stationary mapping check. No motion publisher or controller is started.
set -e
source /opt/ros/humble/setup.bash
source /root/bluesea2/install/setup.bash
export ROS_DOMAIN_ID="${STAGE2_DOMAIN_ID:-91}" ROS_LOCALHOST_ONLY=1
cd -- "$(dirname -- "$0")"

duplex=/root/navigation_validation/stage0/duplex_candidate
lidar=/root/bluesea2/install/bluesea2
export PYTHONPATH="$duplex:${PYTHONPATH:-}"
export STAGE2_BRIDGE_CONFIG="${STAGE2_BRIDGE_CONFIG:-$duplex/duplex_interfaces.yaml}"
out=$(mktemp -d /home/sunrise/stage2-map-check-XXXXXX)
cat /proc/sys/kernel/random/boot_id > "$out/boot_id.txt"
sha256sum "$STAGE2_BRIDGE_CONFIG" > "$out/odom_config.sha256"
echo "Evidence: $out"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 "$duplex/robot_clock.py" wait --timeout 15 > "$out/clock.log"
python3 wheel_odom.py > "$out/odom.log" 2>&1 & pids+=("$!")
"$lidar/lib/bluesea2/bluesea2_node" --ros-args --params-file "$lidar/share/bluesea2/params/udp_lidar.yaml" > "$out/lidar.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml > "$out/model.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file slam_candidate.yaml -p use_sim_time:=false > "$out/slam.log" 2>&1 & pids+=("$!")
python3 check_mapping.py "$out/report.json" "${1:-0}"
for pid in "${pids[@]}"; do kill -0 "$pid"; done
