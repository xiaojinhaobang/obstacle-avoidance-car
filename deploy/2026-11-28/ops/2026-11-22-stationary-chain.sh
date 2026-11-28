set -e
cd "$1"
test "$(cat /proc/sys/kernel/random/boot_id)" = 29f238bc-f223-45b9-80de-fc4f398e2f1c
source /opt/ros/humble/setup.bash
source /root/bluesea2/install/setup.bash
export ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1
test -z "$(timeout 5 ros2 node list --no-daemon --spin-time .6)"
python3 -c 'import yaml; assert yaml.safe_load(open("bridge_config.yaml"))["stage0_duplex_base_bridge"]["ros__parameters"]["enable_motion"] is False'
trial=/home/sunrise/stage4-single14-lze81wm0
export PYTHONPATH="$trial:/root/navigation_validation/stage0/duplex_candidate:${PYTHONPATH:-}"
serial_device=/dev/ttyUSB0
if fuser "$serial_device"; then exit 1; fi
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
  ip addr del 192.168.158.15/24 dev eth0
}
ip addr add 192.168.158.15/24 dev eth0
trap cleanup EXIT
ros=/opt/ros/humble/lib
lidar=/root/bluesea2/install/bluesea2
"$lidar/lib/bluesea2/bluesea2_node" --ros-args --params-file "$lidar/share/bluesea2/params/udp_lidar.yaml" >lidar.log 2>&1 & pids+=("$!")
"$ros/robot_state_publisher/robot_state_publisher" --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml >model.log 2>&1 & pids+=("$!")
"$ros/robot_localization/ekf_node" --ros-args --params-file "$trial/ekf_mapping_candidate.yaml" >ekf.log 2>&1 & pids+=("$!")
python3 -B "$trial/ekf_odom_candidate.py" >adapter.log 2>&1 & pids+=("$!")
"$ros/nav2_map_server/map_server" --ros-args -p yaml_filename:=/home/sunrise/square-map-1FAIkF/final.yaml >map.log 2>&1 & pids+=("$!")
"$ros/nav2_amcl/amcl" --ros-args --params-file "$trial/amcl_candidate.yaml" >amcl.log 2>&1 & pids+=("$!")
for node in /map_server /amcl; do
  for transition in configure activate; do timeout 12 ros2 lifecycle set --no-daemon --spin-time 2 "$node" "$transition"; done
done
python3 -B 2026-11-22-stationary-bridge.py --seconds 30 --clock-timeout 8 --report bridge.json --ros-args --params-file bridge_config.yaml >bridge.log 2>&1 & bridge_pid=$!; pids+=("$bridge_pid")
timeout 30 python3 -B "$trial/check_localization.py" localization.json --stationary --seed 0 0 0
timeout 16 python3 -B 2026-11-22-stationary-observer.py sensor-chain.json
wait "$bridge_pid"
if fuser "$serial_device"; then exit 1; fi
