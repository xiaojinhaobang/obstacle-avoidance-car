#!/usr/bin/env bash
# Compare two static maps from a saved pose on an isolated ROS domain.
set -e
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1
cd -- "$(dirname -- "$0")"

ros=/opt/ros/humble/lib
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

pose=$(python3 -c 'import json; print(*json.load(open("audit.json"))["first_base_xy_yaw"])')
read -r x y yaw <<< "$pose"
"$ros/tf2_ros/static_transform_publisher" --x "$x" --y "$y" --yaw "$yaw" \
    --frame-id map --child-frame-id base_link > tf.log 2>&1 & tf_pid=$!
pids+=("$tf_pid")

for variant in original candidate; do
    "$ros/nav2_map_server/map_server" --ros-args -p "yaml_filename:=$PWD/$variant/map.yaml" \
        > "$variant/map_server.log" 2>&1 & map_pid=$!
    pids+=("$map_pid")
    timeout 15s ros2 lifecycle set /map_server configure
    timeout 15s ros2 lifecycle set /map_server activate
    "$ros/nav2_planner/planner_server" --ros-args --params-file planner_candidate.yaml \
        > "$variant/planner.log" 2>&1 & planner_pid=$!
    pids+=("$planner_pid")
    timeout 15s ros2 lifecycle set /planner_server configure
    timeout 15s ros2 lifecycle set /planner_server activate
    timeout 30s python3 check_planning.py "$variant/report.json" --recorded-pose audit.json
    kill -TERM "$planner_pid" "$map_pid"
    wait "$planner_pid" "$map_pid" 2>/dev/null || true
    pids=("$tf_pid")
done
