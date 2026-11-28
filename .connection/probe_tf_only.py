import subprocess,shlex,json
from pathlib import Path
code=r"""
import pathlib,subprocess,os,signal,json,yaml,time
import rclpy
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
out=pathlib.Path('/tmp/robot_facts_tf_verified');out.mkdir(exist_ok=True)
urdf=pathlib.Path('/root/originbot-main/originbot_base/urdf/originbot.urdf').read_text();(out/'rsp.yaml').write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':{'robot_description':urdf,'use_sim_time':False}}}))
rclpy.init();n=rclpy.create_node('facts_tf_observer');edges={};subs=[]
def cb(m):
 for t in m.transforms:edges[(t.header.frame_id,t.child_frame_id)]={'parent':t.header.frame_id,'child':t.child_frame_id,'gid':None,'xyz':[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],'quaternion':[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]}
subs.append(n.create_subscription(TFMessage,'/tf',cb,qos_profile_sensor_data));subs.append(n.create_subscription(TFMessage,'/tf_static',cb,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
procs=[];logs=[];result={}
try:
 for args,name in [(['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(out/'rsp.yaml')],'rsp'),(['ros2','run','joint_state_publisher','joint_state_publisher'],'jsp')]:
  f=open(out/(name+'.log'),'w');logs.append(f);procs.append(subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
 start=time.monotonic()
 while time.monotonic()-start<8:rclpy.spin_once(n,timeout_sec=0.03)
 result={'edges':list(edges.values()),'publishers':{topic:[{'node':e.node_name,'gid':list(e.endpoint_gid)} for e in n.get_publishers_info_by_topic(topic)] for topic in ['/tf','/tf_static']}}
 v=subprocess.run(['ros2','run','tf2_tools','view_frames'],cwd=out,text=True,capture_output=True,timeout=10);result['view_frames']={'exit_code':v.returncode,'stdout':v.stdout,'stderr':v.stderr}
 result['tf_echo']={}
 for t in ['/tf','/tf_static']:
  try:
   v=subprocess.run(['ros2','topic','echo',t,'--once'],text=True,capture_output=True,timeout=5);result['tf_echo'][t]={'exit_code':v.returncode,'stdout':v.stdout,'stderr':v.stderr}
  except subprocess.TimeoutExpired:result['tf_echo'][t]={'status':'timeout'}
finally:
 for p in procs:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in procs:
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=3)
 for f in logs:f.close()
 n.destroy_node();rclpy.shutdown()
 result['exit_codes']=[p.returncode for p in procs]
(out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /root/originbot-main/install/setup.bash && python3 -'
r=subprocess.run(['ssh','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=code,text=True,encoding='utf-8',capture_output=True,timeout=45)
Path('.connection/logs/2026-11-15-live-tf.json').write_text(r.stdout,encoding='utf-8');print(r.stderr)
if r.returncode:raise SystemExit(r.returncode)
d=json.loads(r.stdout);print(json.dumps({'edges':d['edges'],'exit_codes':d['exit_codes'],'view_frames':d['view_frames']},ensure_ascii=True))
