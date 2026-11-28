#!/usr/bin/env bash
# Localization, planning and a bounded FollowPath trial on the existing map server.
set -e
case "${1:-planning}" in
    planning|live-planning|corner-planning|single-planning|nearby|stationary|scan|follow-check|follow-run|follow-corner|follow-corner-task|follow-single|follow-single-aligned) mode=${1:-planning} ;;
    *) echo 'Unknown stage3 test mode' >&2; exit 2 ;;
esac
if [[ "$mode" = corner-planning || "$mode" = follow-corner* ]] && [ "$#" -ne 8 ]; then
    echo "Usage: $mode SEED_X SEED_Y SEED_YAW CORNER_X CORNER_Y GOAL_X GOAL_Y" >&2
    exit 2
fi
if [[ "$mode" = single-planning || "$mode" = follow-single* ]] && [ "$#" -ne 3 ] && [ "$#" -ne 6 ]; then
    echo "Usage: $mode GOAL_X GOAL_Y [SEED_X SEED_Y SEED_YAW]" >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
source /root/bluesea2/install/setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
cd -- "$(dirname -- "$0")"

duplex=/root/navigation_validation/stage0/duplex_candidate
lidar=/root/bluesea2/install/bluesea2
export PYTHONPATH="$duplex:${PYTHONPATH:-}" STAGE2_BRIDGE_CONFIG="$duplex/duplex_interfaces.yaml"
out=$(mktemp -d "/home/sunrise/stage3-$mode-XXXXXX")
printf 'Evidence: %s\n' "$out"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

activate_node() {
    timeout 12s ros2 lifecycle set --no-daemon --spin-time 2 "$1" configure
    timeout 12s ros2 lifecycle set --no-daemon --spin-time 2 "$1" activate
}

python3 "$duplex/robot_clock.py" wait --timeout 15 > "$out/clock.log"
if [[ "$mode" == follow-* ]]; then
    config=${STAGE3_FOLLOW_BRIDGE_CONFIG:-/home/sunrise/square-map-1FAIkF/bridge_config.yaml}
    python3 - "$config" "$out/bridge_config.yaml" <<'PY'
import sys
import yaml

with open(sys.argv[1]) as source:
    config = yaml.safe_load(source)
params = config['stage0_duplex_base_bridge']['ros__parameters']
assert params['enable_motion'] is False
params.update(wheel_limit_mps=.12, angular_limit_radps=.35)
with open(sys.argv[2], 'w') as destination:
    yaml.safe_dump(config, destination)
PY
    python3 -c 'from duplex_base_bridge import main; from encoder_clock import EncoderClock; main(clock_factory=EncoderClock)' \
        --seconds 120 --clock-timeout 10 --report "$out/bridge.json" --ros-args --params-file "$out/bridge_config.yaml" \
        > "$out/bridge.log" 2>&1 & pids+=("$!")
    python3 ekf_odom_candidate.py > "$out/odom_adapter.log" 2>&1 & pids+=("$!")
    /opt/ros/humble/lib/robot_localization/ekf_node --ros-args --params-file ekf_mapping_candidate.yaml \
        > "$out/ekf.log" 2>&1 & pids+=("$!")
else
    python3 /home/sunrise/stage2_mapping/wheel_odom.py > "$out/odom.log" 2>&1 & pids+=("$!")
fi
"$lidar/lib/bluesea2/bluesea2_node" --ros-args --params-file "$lidar/share/bluesea2/params/udp_lidar.yaml" > "$out/lidar.log" 2>&1 & pids+=("$!")
/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml > "$out/model.log" 2>&1 & pids+=("$!")
if [ "$mode" = scan ]; then
    timeout 22s python3 capture_nearby.py "$out/scans.npz" --frame odom
    exit
fi
/opt/ros/humble/lib/nav2_amcl/amcl --ros-args --params-file amcl_candidate.yaml > "$out/amcl.log" 2>&1 & pids+=("$!")
activate_node /amcl
case "$mode" in
    corner-planning|follow-corner*) localization_args=(--stationary --seed "${@:2:3}") ;;
    live-planning) localization_args=(--stationary) ;;
    single-planning|follow-single*)
        localization_args=(--stationary)
        if [ "$#" -eq 6 ]; then localization_args+=(--seed "${@:4:3}"); fi
        ;;
    stationary|follow-*) localization_args=(--stationary "${@:2}") ;;
    *) localization_args=("${@:2}") ;;
esac
timeout 48s python3 check_localization.py "$out/localization.json" "${localization_args[@]}"

case "$mode" in
    nearby|stationary|corner-planning|follow-corner*|single-planning|follow-single*)
        timeout 22s python3 capture_nearby.py "$out/scans.npz"
        if [[ "$mode" = nearby || "$mode" = stationary ]]; then exit; fi
        ;;
esac

/opt/ros/humble/lib/nav2_planner/planner_server --ros-args --params-file planner_candidate.yaml > "$out/planner.log" 2>&1 & pids+=("$!")
activate_node /planner_server
if [[ "$mode" == follow-* ]]; then
    if [[ "$mode" = follow-corner* ]]; then
        timeout 40s python3 check_planning.py "$out/corner_plan.json" --corner-goals "${@:5}"
    elif [[ "$mode" = follow-single* ]]; then
        timeout 40s python3 check_planning.py "$out/single_plan.json" --single-goal "${@:2:2}"
    fi
    /opt/ros/humble/lib/nav2_controller/controller_server --ros-args --params-file controller_candidate.yaml \
        -r cmd_vel:=/stage3/follow_cmd > "$out/controller.log" 2>&1 & pids+=("$!")
    activate_node /controller_server
    if [ "$mode" = follow-corner-task ]; then
        timeout -k 8s 80s python3 navigation_task.py "$out" > "$out/task_server.log" 2>&1 &
        task_pid=$!
        pids+=("$task_pid")
        client_rc=0
        timeout -k 8s 78s python3 navigation_task.py "$out" --call || client_rc=$?
        server_rc=0
        wait "$task_pid" || server_rc=$?
        if [ "$client_rc" -ne 0 ]; then exit "$client_rc"; fi
        exit "$server_rc"
    fi
    follow_args=()
    follow_deadline=38s
    case "$mode" in
        follow-run) follow_args=(--run) ;;
        follow-corner) follow_args=(--corner-run); follow_deadline=62s ;;
        follow-single) follow_args=(--single-run); follow_deadline=54s ;;
        follow-single-aligned) follow_args=(--single-run --aligned-only) ;;
    esac
    timeout -k 4s "$follow_deadline" python3 follow_path.py "$out" "${follow_args[@]}"
    exit
fi
case "$mode" in
    corner-planning) planning_args=(--corner-goals "${@:5}") ;;
    live-planning) planning_args=(--live-goals "${@:2}") ;;
    single-planning) planning_args=(--single-goal "${@:2:2}") ;;
    *) planning_args=() ;;
esac
timeout 40s python3 check_planning.py "$out/report.json" "${planning_args[@]}"
