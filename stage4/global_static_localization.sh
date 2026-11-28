#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1
cd /home/sunrise/short08-PsSgVm
out=$(mktemp -d /home/sunrise/global-static-XXXXXX)
echo "EVIDENCE=$out"
pids=()
cleanup(){ for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT
run(){ local log=$1; shift; "$@" > "$out/$log.log" 2>&1 & pids+=("$!"); }
run odom /opt/ros/humble/lib/tf2_ros/static_transform_publisher 0 0 0 0 0 0 odom base_link
run model /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml
run map /opt/ros/humble/lib/nav2_map_server/map_server --ros-args -p yaml_filename:=/home/sunrise/square-map-h62sUy/final.yaml
run amcl /opt/ros/humble/lib/nav2_amcl/amcl --ros-args --params-file amcl_candidate.yaml
sleep 4
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 lifecycle set /amcl configure
ros2 lifecycle set /amcl activate
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty '{}'
sleep 3
for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do timeout 5 ros2 service call /request_nomotion_update std_srvs/srv/Empty '{}'; done
timeout 8 ros2 topic echo /amcl_pose --once > "$out/pose.yaml"
cat "$out/pose.yaml"