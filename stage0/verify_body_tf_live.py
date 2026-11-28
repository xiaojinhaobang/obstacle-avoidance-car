
import pathlib,subprocess,time,json,signal,os,yaml,math
import rclpy
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy
from ament_index_python.packages import get_package_prefix
root=pathlib.Path('/root/navigation_validation');d=root/'stage0/body_tf_candidate'
import argparse
parser=argparse.ArgumentParser();parser.add_argument('--output-prefix',default=str(root/'logs'/('body-tf-live-'+str(time.monotonic_ns()))));args=parser.parse_args();prefix=pathlib.Path(args.output_prefix);prefix.parent.mkdir(parents=True,exist_ok=True)
c=yaml.safe_load((d/'body_yaw.yaml').read_text())['stage0_body_yaw']['ros__parameters']
rclpy.init();n=rclpy.create_node('stage0_body_tf_live_check');raw={};received=[];edges=[]
def got_raw(m):raw[(m.header.stamp.sec,m.header.stamp.nanosec)]=m
subs=[n.create_subscription(Imu,c['input_topic'],got_raw,1000),n.create_subscription(Imu,c['output_topic'],received.append,1000),n.create_subscription(TFMessage,'/tf_static',lambda m:edges.extend(m.transforms),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
end=time.monotonic()+2
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
for t in ['/tf','/tf_static',c['input_topic'],c['output_topic']]:assert n.count_publishers(t)==0,'existing publisher '+t
cmds=[['python3',str(root/'stage0/body_yaw.py'),'--seconds','24','--report',str(prefix)+'-body.json','--ros-args','--params-file',str(d/'body_yaw.yaml')],
 [str(pathlib.Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'),'--ros-args','-r','__node:=stage0_model_publisher','--params-file',str(d/'robot_state_publisher.yaml')],
 ['python3','-u',str(root/'stage0/timed_yaw_observe.py'),'--facts',str(root/'stage0/timed_candidate_facts.yaml'),'--output-prefix',str(prefix)+'-source','--seconds','10','--ros']]
logs=[open(str(prefix)+'-'+str(i)+'.log','w') for i in range(3)];ps=[subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True) for cmd,log in zip(cmds,logs)]
try:
 until=time.monotonic()+45
 while (ps[0].poll() is None or ps[2].poll() is None) and time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.01)
 assert ps[0].poll() is not None and ps[2].poll() is not None,'bounded capture timeout; inspect logs'
 end=time.monotonic()+.2
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 source=json.loads(pathlib.Path(str(prefix)+'-source-result.json').read_text());body=json.loads(pathlib.Path(str(prefix)+'-body.json').read_text())
 pairs=[]
 for m in received:
  key=(m.header.stamp.sec,m.header.stamp.nanosec);assert key in raw,'derived stamp not in raw stream';r=raw[key]
  pairs.append([*key,r.angular_velocity.z,m.angular_velocity.z])
  assert m.header.frame_id==c['target_frame'] and r.header.frame_id==c['source_frame']
  assert m.angular_velocity.z==r.angular_velocity.z
  assert m.linear_acceleration_covariance[0]==-1 and m.orientation_covariance[0]==-1
 assert ps[0].returncode==0 and ps[2].returncode==0 and source['fault'] is None,source['fault']
 assert len(received)>600 and body['rejected']==0,(len(received),body)
 timestamps=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in received]
 assert all(b>a for a,b in zip(timestamps,timestamps[1:]))
 unique={(x.header.frame_id,x.child_frame_id) for x in edges};assert ('base_link','laser_link') in unique and not any(x[1] in ['imu_link','icm40607_link','odom'] for x in unique)
 out={'output_prefix':str(prefix),'pass':True,'raw_messages':len(raw),'body_messages':len(received),'body_stats':body,'source_fault':source['fault'],'frame_id':c['target_frame'],'frequency_hz':(len(timestamps)-1)/(timestamps[-1]-timestamps[0]),'z_mean_deg_s':sum(math.degrees(m.angular_velocity.z) for m in received)/len(received),'stamps_preserved':True,'fixed_edges':sorted(unique),'raw_body_pairs':pairs,'last_angular_covariance':list(received[-1].angular_velocity_covariance),'orientation_available':False,'acceleration_available':False,'motor_commands_sent':False,'odom_tf_published':False,'physical_imu_tf_published':False,'persistent_services_added':False}
 pathlib.Path(str(prefix)+'-report.json').write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items() if k!='raw_body_pairs'}))
finally:
 for p in ps:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in ps:
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=3)
 for log in logs:log.close()
 n.destroy_node();rclpy.shutdown()
