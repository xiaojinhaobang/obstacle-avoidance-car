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
timeout 45 python3 check_localization.py "$out/localization.json" --stationary --seed .343 .746 .013
run planner /opt/ros/humble/lib/nav2_planner/planner_server --ros-args --params-file continuous_planner.yaml
run controller /opt/ros/humble/lib/nav2_controller/controller_server --ros-args --params-file controller_candidate.yaml -r cmd_vel:=/stage3/follow_cmd
sleep 2
activate /planner_server
activate /controller_server
cat > "$out/alternatives.py" <<'ALT_PY'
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
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer,TransformListener
from continuous_path_check import check_swept_circle,goal_endpoint_matches
out=Path(sys.argv[1]);old=json.load(open(sys.argv[2]))
route=old['adapter']['sweep_conflict']['route_xy'];target=route[-1]
x,y,yaw=old['adapter']['approach_target']['start_xy_yaw']
rclpy.init();n=rclpy.create_node('alternative_route_check');buf=Buffer();listener=TransformListener(buf,n)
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
start=(tr.translation.x,tr.translation.y)
def pose(x,y,h):
 p=PoseStamped();p.header.frame_id='map';p.pose.position.x=x;p.pose.position.y=y
 p.pose.orientation.z=math.sin(h/2);p.pose.orientation.w=math.cos(h/2)
 return p
def plan(src,dest):
 g=ComputePathToPose.Goal();g.planner_id='Hybrid15';g.use_start=True;g.start=src;g.goal=dest
 h=future(planner.send_goal_async(g))
 if not h.accepted:raise RuntimeError('rejected')
 result=future(h.get_result_async())
 if result.status!=4 or not result.result.path.poses:raise RuntimeError('no path status '+str(result.status))
 return result.result.path.poses
results=[]
for side in (-.85,):
 rec={'side_m':side}
 try:
  cm=future(cost.call_async(GetCostmap.Request())).map
  waypoint=(start[0]+.65*math.cos(heading)-side*math.sin(heading),start[1]+.65*math.sin(heading)+side*math.cos(heading))
  first=plan(pose(*start,heading),pose(*waypoint,yaw))
  second=plan(first[-1],pose(*target,yaw))
  poses=first+second
  points=[(p.pose.position.x,p.pose.position.y) for p in poses]
  after=future(cost.call_async(GetCostmap.Request())).map
  info,meta=grids[-1].info,cm.metadata
  gg=(info.width,info.height,info.resolution,(info.origin.position.x,info.origin.position.y))
  cg=(meta.size_x,meta.size_y,meta.resolution,(meta.origin.position.x,meta.origin.position.y))
  conflict={}
  rec.update(waypoint=waypoint,path_points=points,path_length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:])),
    costmap_unchanged=bytes(cm.data)==bytes(after.data),costmap_sha256=hashlib.sha256(bytes(cm.data)).hexdigest(),
    endpoint_ok=goal_endpoint_matches(points[-1],target,cg,allow_cell_center=True),
    join_error_m=math.dist((first[-1].pose.position.x,first[-1].pose.position.y),(second[0].pose.position.x,second[0].pose.position.y)),
    scan_age_s=time.monotonic()-scans[-1][0])
  def angle(p):
   q=p.pose.orientation
   return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  angles=[angle(p) for p in poses]
  steps=[(math.dist(points[i],points[i+1]),abs(math.remainder(angles[i+1]-angles[i],math.tau))) for i in range(len(points)-1)]
  rec['join_yaw_error_rad']=abs(math.remainder(angle(first[-1])-angle(second[0]),math.tau))
  rec['initial_yaw_error_rad']=abs(math.remainder(angles[0]-heading,math.tau))
  rec['max_yaw_step_rad']=max(d for _,d in steps)
  rec['min_sampled_radius_m']=min((dist/d for dist,d in steps if dist>1e-6 and d>1e-6),default=None)
  rec['lateral_range_m']=[min(-(a-start[0])*math.sin(heading)+(b-start[1])*math.cos(heading) for a,b in points),max(-(a-start[0])*math.sin(heading)+(b-start[1])*math.cos(heading) for a,b in points)]
  rec['path_headings_rad']=angles
  rec['sweep_ok']=check_swept_circle([start,*points,target],(grids[-1].data,gg),(cm.data,cg),math.hypot(.1325,.0915)+.03,inflation_center_margin=.03,conflict=conflict)
  import numpy as np
  grid=np.asarray(grids[-1].data,dtype=np.int16).reshape((info.height,info.width)).copy()
  raw=np.asarray(cm.data,dtype=np.uint8).reshape((meta.size_y,meta.size_x))
  board=np.argwhere(raw==254)
  grid[raw==254]=100
  board_xy=np.column_stack((meta.origin.position.x+(board[:,1]+.5)*meta.resolution,meta.origin.position.y+(board[:,0]+.5)*meta.resolution))
  np.savez(out/'tracking-map.npz',grid=grid,origin=np.array([info.origin.position.x,info.origin.position.y]),resolution=info.resolution,board=board_xy)
  (out/'tracking-plan.json').write_text(json.dumps({'path_points':points,'path_yaws_rad':angles,'recorded_start_xy_yaw':[start[0],start[1],heading],'goal_xy':target}))
  rec['conflict']=conflict
 except Exception as e:rec['error']=repr(e)
 results.append(rec)
report={'start':start,'heading':heading,'goal':target,'results':results}
(out/'alternatives.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
ALT_PY
timeout 90 python3 "$out/alternatives.py" "$out" /home/sunrise/short08-evidence-B1Dg6O/continuous-task.json




