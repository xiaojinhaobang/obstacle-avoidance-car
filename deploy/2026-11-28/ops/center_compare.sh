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
cfg=yaml.safe_load(Path('center-bias.yaml').read_text())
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
timeout 45 python3 check_localization.py "$out/localization.json" --stationary --seed .435 .748 -.064
run planner /opt/ros/humble/lib/nav2_planner/planner_server --ros-args --params-file continuous_planner.yaml
run controller /opt/ros/humble/lib/nav2_controller/controller_server --ros-args --params-file controller_candidate.yaml -r cmd_vel:=/stage3/follow_cmd
sleep 2
activate /planner_server
activate /controller_server
cat > "$out/comparison.py" <<'CMP_PY'
import json,math,time,sys,hashlib
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rclpy.time import Time
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
from check_planning import check_pose_path
from continuous_path_check import check_swept_circle,goal_endpoint_matches
out=Path(sys.argv[1]);old=json.load(open(sys.argv[2]))
x,y,yaw=old['adapter']['approach_target']['start_xy_yaw']
target=(x+1.6*math.cos(yaw),y+1.6*math.sin(yaw))
rclpy.init();n=rclpy.create_node('stop_position_comparison');buf=Buffer();listener=TransformListener(buf,n)
grids=[];scans=[]
n.create_subscription(OccupancyGrid,'/map',grids.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(LaserScan,'/scan',lambda s:scans.append((time.monotonic(),s)),qos_profile_sensor_data)
cost=n.create_client(GetCostmap,'/global_costmap/get_costmap');planner=ActionClient(n,ComputePathToPose,'/compute_path_to_pose')
def wait(f,timeout=15):
 end=time.monotonic()+timeout
 while not f() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 if not f():raise RuntimeError('timeout')
def future(f):wait(f.done);return f.result()
wait(lambda:grids and scans and cost.service_is_ready() and planner.server_is_ready() and buf.can_transform('map','base_link',Time()))
tr=buf.lookup_transform('map','base_link',Time()).transform
q=tr.rotation;heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
origin=(tr.translation.x,tr.translation.y)
results=[]
for retreat in (0,.05,.10,.15):
 start=(origin[0]-retreat*math.cos(heading),origin[1]-retreat*math.sin(heading))
 cm=future(cost.call_async(GetCostmap.Request())).map
 g=ComputePathToPose.Goal();g.planner_id='Hybrid15';g.use_start=True
 g.start.header.frame_id='map';g.start.pose.position.x,g.start.pose.position.y=start
 g.start.pose.orientation.z=math.sin(heading/2);g.start.pose.orientation.w=math.cos(heading/2)
 g.goal.header.frame_id='map';g.goal.pose.position.x,g.goal.pose.position.y=target
 g.goal.pose.orientation.z=math.sin(yaw/2);g.goal.pose.orientation.w=math.cos(yaw/2)
 def request(a,b):
  h=future(planner.send_goal_async(g))
  if not h.accepted:raise RuntimeError('goal rejected')
  result=future(h.get_result_async())
  return result.status,[(p.pose.position.x,p.pose.position.y) for p in result.result.path.poses]
 rec={'retreat_m':retreat,'start':start}
 try:
  check_pose_path(rec,start,target,grids[-1],cm,request)
  after=future(cost.call_async(GetCostmap.Request())).map
  rec['costmap_unchanged']=bytes(cm.data)==bytes(after.data)
  rec['costmap_sha256']=hashlib.sha256(bytes(cm.data)).hexdigest()
  info,meta=grids[-1].info,cm.metadata
  gg=(info.width,info.height,info.resolution,(info.origin.position.x,info.origin.position.y))
  cg=(meta.size_x,meta.size_y,meta.resolution,(meta.origin.position.x,meta.origin.position.y))
  points=rec['path_points']
  rec['endpoint_ok']=bool(points) and goal_endpoint_matches(points[-1],target,cg,allow_cell_center=True)
  conflict={}
  rec['sweep_ok']=check_swept_circle([start,*points,target],(grids[-1].data,gg),(cm.data,cg),math.hypot(.1325,.0915)+.03,inflation_center_margin=.03,conflict=conflict) if len(points)>=2 else False
  rec['conflict']=conflict
  rec['scan_age_s']=time.monotonic()-scans[-1][0]
 except Exception as e:rec['error']=repr(e)
 results.append(rec)
report={'current':origin,'heading_rad':heading,'goal':target,'results':results}
(out/'comparison.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
CMP_PY
timeout 90 python3 "$out/comparison.py" "$out" /home/sunrise/short08-evidence-wFfGDq/continuous-task.json
