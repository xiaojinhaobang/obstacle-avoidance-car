#!/usr/bin/env bash
set -eo pipefail
case "${1:-}" in --check|--run) mode=$1 ;; *) exit 2 ;; esac
source /opt/ros/humble/setup.bash
source /root/bluesea2/install/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1
cd /home/sunrise/short08-PsSgVm
export PYTHONPATH="$PWD:/root/navigation_validation/stage0/duplex_candidate:${PYTHONPATH:-}"
out=$(mktemp -d /home/sunrise/short08-evidence-XXXXXX)
echo "Evidence: $out"
pids=()
added=0
cleanup() {
 for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
 wait || true
 if [ "$added" = 1 ]; then ip addr del 192.168.158.15/24 dev eth0; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if ! ip -4 addr show eth0 | grep -q '192.168.158.15/24'; then ip addr add 192.168.158.15/24 dev eth0; added=1; fi
ping -c 2 -W 1 192.168.158.98 > "$out/ping.log"
python3 - "$out/bridge_config.yaml" <<'PY'
import sys,yaml
from pathlib import Path
cfg=yaml.safe_load(Path('today-bias-20261127.yaml').read_text())
p=cfg['stage0_duplex_base_bridge']['ros__parameters']
assert p['enable_motion'] is False
p.update(wheel_limit_mps=.12,angular_limit_radps=.35)
Path(sys.argv[1]).write_text(yaml.safe_dump(cfg))
PY
run() { local log=$1; shift; "$@" > "$out/$log.log" 2>&1 & pids+=("$!"); }
activate() {
 python3 - "$1" <<'LIFECYCLE_PY'
import sys,rclpy
from lifecycle_msgs.srv import ChangeState
rclpy.init()
n=rclpy.create_node('short_trial_lifecycle')
c=n.create_client(ChangeState,sys.argv[1]+'/change_state')
if not c.wait_for_service(timeout_sec=15):raise RuntimeError('Lifecycle service not discovered')
for transition in (1,3):
    request=ChangeState.Request()
    request.transition.id=transition
    f=c.call_async(request)
    rclpy.spin_until_future_complete(n,f,timeout_sec=15)
    if not f.done() or not f.result().success:raise RuntimeError('Lifecycle transition failed')
n.destroy_node()
rclpy.shutdown()
LIFECYCLE_PY
}
lidar=/root/bluesea2/install/bluesea2
run bridge python3 run_pwm_capture.py --bridge-dir /home/sunrise/mapping-left-20261126/bridge --encoder-clock --seconds 180 --clock-timeout 10 --report "$out/bridge.json" --ros-args --params-file "$out/bridge_config.yaml"
run relay python3 ekf_odom_candidate.py
run ekf /opt/ros/humble/lib/robot_localization/ekf_node --ros-args --params-file ekf_mapping_candidate.yaml
run model /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args -r __node:=stage0_model_publisher --params-file /home/sunrise/stage2_robot_state_publisher.yaml
run lidar "$lidar/lib/bluesea2/bluesea2_node" --ros-args --params-file "$lidar/share/bluesea2/params/udp_lidar.yaml"
run map /opt/ros/humble/lib/nav2_map_server/map_server --ros-args -p yaml_filename:=/home/sunrise/square-map-h62sUy/final.yaml
run amcl /opt/ros/humble/lib/nav2_amcl/amcl --ros-args --params-file amcl_candidate.yaml
sleep 3
activate /map_server
activate /amcl
timeout 45 python3 check_localization.py "$out/localization.json" --stationary --seed .0688 .7514 -.0152
run planner /opt/ros/humble/lib/nav2_planner/planner_server --ros-args --params-file continuous_planner.yaml
run controller /opt/ros/humble/lib/nav2_controller/controller_server --ros-args --params-file controller_candidate.yaml -r cmd_vel:=/stage3/follow_cmd
sleep 2
activate /planner_server
activate /controller_server
read -r goal_x goal_y < <(python3 - "$out/localization.json" <<'GOAL_PY'
import json,math,sys
x,y,yaw=json.load(open(sys.argv[1]))['amcl_xy_yaw_rad']
print(x+1.6*math.cos(yaw),y+1.6*math.sin(yaw))
GOAL_PY
)
timeout -s TERM -k 6 30 python3 run_continuous_bypass.py "$out" "$goal_x" "$goal_y" --crossing-stop --replan-after-stop --live-replan
if [ "$mode" = --run ]; then
 timeout -s TERM -k 6 75 python3 run_continuous_bypass.py "$out" "$goal_x" "$goal_y" --crossing-stop --replan-after-stop --live-replan --execute
fi
cat "$out/continuous-task.json"



