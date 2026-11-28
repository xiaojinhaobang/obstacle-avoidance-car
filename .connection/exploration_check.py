import subprocess,json,shlex
from pathlib import Path
remote=r"""
import os,subprocess,time,json,pathlib,signal
import rclpy
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from tf2_ros import Buffer,TransformListener
from lifecycle_msgs.srv import GetState
from explore_lite_msgs.msg import ExploreStatus
from std_msgs.msg import Bool
from visualization_msgs.msg import MarkerArray
from rclpy.time import Time
rclpy.init();node=rclpy.create_node('stationary_mapping_verification')
for _ in range(20):rclpy.spin_once(node,timeout_sec=0.1)
assert node.count_publishers('/cmd_vel_commissioning')==0,'manual command publisher exists'
assert node.count_publishers('/cmd_vel')==0,'velocity command publisher exists'
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip(),'serial port in use'
assert not any(n in ('originbot_base','slam_toolbox','bluesea_node') for n in node.get_node_names()),'existing mapping nodes'
a=subprocess.check_output(['ip','-4','addr','show','dev','eth0'],text=True)
if '192.168.158.15/' not in a:subprocess.run(['ip','addr','add','192.168.158.15/24','dev','eth0'],check=True)
assert subprocess.run(['ping','-c','2','-W','1','192.168.158.98'],capture_output=True).returncode==0,'radar unreachable'
out=pathlib.Path('/tmp/rdk_exploration_commissioning');out.mkdir(exist_ok=True)
log=open(out/'slam.log','w');proc=subprocess.Popen(['ros2','launch','originbot_navigation','autonomous_mapping.launch.py','enable_exploration:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
result={'launcher_pid':proc.pid};stats={'scan':[],'odom':[]};maps=[];scans=[];vel=[]
statuses=[];frontiers=[]
status_sub=node.create_subscription(ExploreStatus,"/explore/status",lambda m:statuses.append(m.status),QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
marker_sub=node.create_subscription(MarkerArray,"/explore/frontiers",lambda m:frontiers.append(len(m.markers)),10)
buf=Buffer();listener=TransformListener(buf,node)
def scan(m):stats['scan'].append(time.monotonic());scans.append((m.header.stamp,m.header.frame_id))
def odom(m):stats['odom'].append(time.monotonic());vel.append([m.twist.twist.linear.x,m.twist.twist.angular.z])
subs=[node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data),node.create_subscription(Odometry,'/odom',odom,10),node.create_subscription(OccupancyGrid,'/map',lambda m:maps.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))]
try:
 start=time.monotonic()
 while time.monotonic()-start<25:
  rclpy.spin_once(node,timeout_sec=0.05)
  assert proc.poll() is None,'launch process exited'
  assert node.count_publishers('/cmd_vel_commissioning')==0,'unexpected manual velocity publisher'
 rates={k:{'count':len(v),'hz':(len(v)-1)/(v[-1]-v[0]) if len(v)>1 else None} for k,v in stats.items()}
 lifecycle={}
 for name in ['controller_server','planner_server','bt_navigator','behavior_server','velocity_smoother']:
  client=node.create_client(GetState,'/'+name+'/get_state')
  if client.wait_for_service(timeout_sec=1):
   future=client.call_async(GetState.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=2)
   lifecycle[name]=future.result().current_state.label if future.done() and future.result() else 'timeout'
  else:lifecycle[name]='missing'
 pause=node.create_publisher(Bool,'/explore/resume',10)
 end=time.monotonic()+1
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=0.05)
 pause.publish(Bool(data=False))
 end=time.monotonic()+2
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=0.05)
 result.update(lifecycle=lifecycle,explore_statuses=statuses,frontier_marker_counts=frontiers[-5:],pause_subscribers=node.count_subscribers('/explore/resume'))
 tfok=0;tferrors=[]
 for stamp,frame in scans[-150:-10]:
  try:buf.lookup_transform('odom',frame,Time.from_msg(stamp));tfok+=1
  except Exception as e:tferrors.append(str(e))
 chain={}
 for target,source in [('map','odom'),('odom','base_footprint'),('base_footprint','laser_link')]:
  try:buf.lookup_transform(target,source,Time());chain[target+'->'+source]=True
  except Exception as e:chain[target+'->'+source]=str(e)
 result.update(nodes=node.get_node_names(),nav_publishers=node.count_publishers('/cmd_vel'),base_subscribers=[{'name':x.node_name,'topic_type':x.topic_type} for x in node.get_subscriptions_info_by_topic('/cmd_vel_commissioning')],rates=rates,tf_delayed_success=tfok,tf_delayed_tested=len(scans[-150:-10]),tf_errors=tferrors[:3],tf_chain=chain,nonzero_odom=sum(abs(x)>0.001 or abs(z)>0.001 for x,z in vel),manual_publishers=node.count_publishers('/cmd_vel_commissioning'),map={'width':maps[-1].info.width,'height':maps[-1].info.height,'resolution':maps[-1].info.resolution,'known':sum(x>=0 for x in maps[-1].data)} if maps else None)
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 log.close();node.destroy_node();rclpy.shutdown()
text=(out/'slam.log').read_text(errors='replace')
result['queue_full_lines']=[x for x in text.splitlines() if 'queue is full' in x]
result['warnings_errors']=[x for x in text.splitlines() if 'WARN' in x or 'ERROR' in x][:20]
result['log_tail']=text.splitlines()[-12:]
result['explore_log']=[x for x in text.splitlines() if '[explore' in x or 'explore_node' in x][-35:]
(out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/bluesea2/install/setup.bash && source /root/exploration_ws/install/setup.bash && python3 -'
r=subprocess.run(['ssh','-o','BatchMode=yes','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=remote,text=True,capture_output=True,timeout=85)
Path('.connection/logs/2026-11-09-exploration-commissioning.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},ensure_ascii=False,indent=2),encoding='utf-8')
print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
