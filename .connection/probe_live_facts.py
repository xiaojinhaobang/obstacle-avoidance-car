import subprocess,shlex,json
from pathlib import Path
code=r"""
import os,time,json,pathlib,subprocess,signal,statistics,concurrent.futures,math
import rclpy
from sensor_msgs.msg import Imu,LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('robot_facts_live_probe')
for _ in range(20):rclpy.spin_once(n,timeout_sec=0.1)
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip()
assert n.count_publishers('/cmd_vel_imu_commissioning')==0
assert not any(t in types for t,types in n.get_topic_names_and_types() for t in ['nav_msgs/msg/Odometry','sensor_msgs/msg/Imu','sensor_msgs/msg/LaserScan'])
out=pathlib.Path('/tmp/robot_facts_live');out.mkdir(exist_ok=True)
procs=[];logs=[];result={'probe_mode':'temporary existing calibrated driver, UDP radar, RSP/JSP; no mapping or EKF; no command publisher','parameter_changes':False}
def launch(args,name):
 f=open(out/(name+'.log'),'w');p=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);procs.append(p);logs.append(f)
def cli(args,seconds=8):
 try:
  p=subprocess.run(args,text=True,capture_output=True,timeout=seconds);return {'args':args,'exit_code':p.returncode,'stdout':p.stdout,'stderr':p.stderr}
 except subprocess.TimeoutExpired as e:return {'args':args,'status':'bounded_capture_timeout','stdout':(e.stdout or b'').decode(errors='replace') if isinstance(e.stdout,bytes) else e.stdout,'stderr':(e.stderr or b'').decode(errors='replace') if isinstance(e.stderr,bytes) else e.stderr}
values={};edges={};subs=[]
def sensor(topic,m):
 now=n.get_clock().now().nanoseconds*1e-9;stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 rec=values.setdefault(topic,{'receive':[],'stamp':[],'age':[],'first':message_to_ordereddict(m)})
 rec['receive'].append(time.monotonic());rec['stamp'].append(stamp);rec['age'].append(now-stamp)
def transforms(m):
 gid=None
 for t in m.transforms:edges[(t.header.frame_id,t.child_frame_id)]= {'parent':t.header.frame_id,'child':t.child_frame_id,'transform':message_to_ordereddict(t.transform),'stamp':message_to_ordereddict(t.header.stamp),'publisher_gid':gid}
for topic,kind in [('/odom',Odometry),('/imu/data_raw',Imu),('/scan',LaserScan)]:subs.append(n.create_subscription(kind,topic,lambda m,t=topic:sensor(t,m),qos_profile_sensor_data))
subs.append(n.create_subscription(TFMessage,'/tf',transforms,qos_profile_sensor_data));subs.append(n.create_subscription(TFMessage,'/tf_static',transforms,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
try:
 addr=subprocess.check_output(['ip','-4','addr','show','eth0'],text=True)
 if '192.168.158.15/' not in addr:subprocess.run(['ip','addr','add','192.168.158.15/24','dev','eth0'],check=True);result['temporary_network_addition']='192.168.158.15/24 on eth0'
 assert subprocess.run(['ping','-c','2','-W','1','192.168.158.98'],capture_output=True).returncode==0,'radar unreachable'
 launch(['ros2','launch','originbot_base','icm40607_calibrated.launch.py'],'base_imu')
 urdf=pathlib.Path('/root/originbot-main/originbot_base/urdf/originbot.urdf').read_text()
 (out/'rsp.yaml').write_text(__import__('yaml').safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':urdf,'use_sim_time':False}}}))
 launch(['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(out/'rsp.yaml')],'rsp')
 launch(['ros2','run','joint_state_publisher','joint_state_publisher'],'jsp')
 launch(['ros2','run','bluesea2','bluesea2_node','--ros-args','-r','__node:=bluesea_node','--params-file','/root/bluesea2/install/bluesea2/share/bluesea2/params/udp_lidar.yaml'],'radar')
 started=time.monotonic()
 while time.monotonic()-started<18:
  rclpy.spin_once(n,timeout_sec=0.03)
  assert n.count_publishers('/cmd_vel_imu_commissioning')==0,'unexpected motor command publisher'
 result['metrics']={}
 for topic,v in values.items():
  times=v['receive'];st=v['stamp'];ages=v['age'];result['metrics'][topic]={'count':len(times),'hz':(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else None,'frame_id':v['first']['header']['frame_id'],'stamp_nonzero':all(x>0 for x in st),'stamp_strictly_monotonic':all(b>a for a,b in zip(st,st[1:])),'max_stamp_gap_sec':max((b-a for a,b in zip(st,st[1:])),default=None),'age_min_sec':min(ages),'age_max_sec':max(ages),'age_median_sec':statistics.median(ages),'first_message':v['first']}
 result['edges']=list(edges.values());result['graph_topics']=n.get_topic_names_and_types();result['graph_nodes']=n.get_node_names_and_namespaces();result['endpoints']={}
 for topic,_ in result['graph_topics']:
  if topic in ['/odom','/imu/data_raw','/scan','/tf','/tf_static']:
   result['endpoints'][topic]={'publishers':[{'node':x.node_name,'namespace':x.node_namespace,'gid':list(x.endpoint_gid)} for x in n.get_publishers_info_by_topic(topic)],'subscribers':[{'node':x.node_name,'namespace':x.node_namespace} for x in n.get_subscriptions_info_by_topic(topic)]}
 commands=[['ros2','topic','list','-t'],['ros2','node','list']]
 for topic in ['/odom','/imu/data_raw','/scan']:commands.extend([['ros2','topic','echo',topic,'--once'],['ros2','topic','hz',topic]])
 commands.extend([['ros2','topic','echo','/tf','--once'],['ros2','topic','echo','/tf_static','--once']])
 for node in ['/originbot_base','/bluesea_node','/robot_state_publisher','/joint_state_publisher']:
  commands.extend([['ros2','node','info',node],['ros2','param','list',node]])
 for param in ['port_name','pub_odom','use_imu','imu_raw_mode','correct_factor_vx','correct_factor_vth','imu_frame_id','imu_gyro_bias_x','imu_gyro_bias_y','imu_gyro_bias_z']:
  commands.append(['ros2','param','get','/originbot_base',param])
 with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:result['cli_evidence']=list(pool.map(lambda a:cli(a,7),commands))
 result['view_frames']=cli(['bash','-c','cd /tmp/robot_facts_live && ros2 run tf2_tools view_frames'],12)
 result['command_publishers']=n.count_publishers('/cmd_vel_imu_commissioning')
finally:
 for p in procs:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in procs:
  try:p.wait(timeout=6)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=4)
 for f in logs:f.close()
 n.destroy_node();rclpy.shutdown()
 result['exit_codes']=[p.returncode for p in procs]
 (out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/bluesea2/install/setup.bash && source /root/imu_integration_ws/install/setup.bash && PYTHONUNBUFFERED=1 python3 -'
r=subprocess.run(['ssh','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=code,text=True,encoding='utf-8',capture_output=True,timeout=150)
Path('.connection/logs/2026-11-15-live-facts.json').write_text(r.stdout,encoding='utf-8');Path('.connection/logs/2026-11-15-live-facts.stderr').write_text(r.stderr,encoding='utf-8')
if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);print(json.dumps({'metrics':{k:{x:v[x] for x in ['count','hz','frame_id','stamp_nonzero','stamp_strictly_monotonic','max_stamp_gap_sec','age_median_sec']} for k,v in d['metrics'].items()},'edges':[(x['parent'],x['child']) for x in d['edges']],'exit_codes':d['exit_codes'],'view_frames':d['view_frames'],'command_publishers':d['command_publishers']},ensure_ascii=True))
