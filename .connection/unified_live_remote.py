import json,subprocess,time,signal,os,math,statistics
from pathlib import Path
import rclpy,yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
root=Path('/root/navigation_validation/stage0/unified_candidate');prefix=Path('/root/navigation_validation/logs')/('unified-live-'+str(time.time_ns()))
c=yaml.safe_load((root/'sensor_interfaces.yaml').read_text())['stage0_unified_sensor_reader']['ros__parameters']
rclpy.init();n=rclpy.create_node('unified_static_verifier');msgs={k:[] for k in ['odom','raw','body','status']};ages=[];subs=[]
def got(m,key):
 msgs[key].append(m)
 if key!='status':ages.append(n.get_clock().now().nanoseconds*1e-9-m.header.stamp.sec-m.header.stamp.nanosec*1e-9)
for key,t,topic in [('odom',Odometry,c['odom_topic']),('raw',Imu,c['raw_imu_topic']),('body',Imu,c['body_imu_topic']),('status',String,c['status_topic'])]:subs.append(n.create_subscription(t,topic,lambda m,key=key:got(m,key),1000))
end=time.monotonic()+2
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
for topic in [c[k] for k in ['odom_topic','raw_imu_topic','body_imu_topic','status_topic']]:assert n.count_publishers(topic)==0,'existing publisher '+topic
assert not subprocess.run(['fuser',c['serial_device']],capture_output=True).stdout.strip(),'serial occupied'
log=open(str(prefix)+'.log','w');p=subprocess.Popen(['python3',str(root/'unified_sensor_reader.py'),'--seconds','20','--clock-timeout','15','--report',str(prefix)+'-reader.json','--ros-args','--params-file',str(root/'sensor_interfaces.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True);owners=None
try:
 until=time.monotonic()+45
 while p.poll() is None and time.monotonic()<until:
  rclpy.spin_once(n,timeout_sec=.01)
  if len(msgs['odom'])>20 and owners is None:owners={c[k]:[e.node_name for e in n.get_publishers_info_by_topic(c[k])] for k in ['odom_topic','raw_imu_topic','body_imu_topic']}
 assert p.poll() is not None,'bounded capture timeout'
 for _ in range(10):rclpy.spin_once(n,timeout_sec=.02)
 d=json.loads(Path(str(prefix)+'-reader.json').read_text())
 stamp=lambda m:(m.header.stamp.sec,m.header.stamp.nanosec)
 raw={stamp(m):m for m in msgs['raw']}
 stamps_good={k:all(stamp(b)>stamp(a) for a,b in zip(msgs[k],msgs[k][1:])) for k in ['odom','raw','body']}
 pair_good=all(stamp(m) in raw and raw[stamp(m)].angular_velocity.z==m.angular_velocity.z and m.header.frame_id==c['base_frame'] and m.orientation_covariance[0]==-1 and m.linear_acceleration_covariance[0]==-1 for m in msgs['body'])
 zero=all(m.twist.twist.linear.x==m.twist.twist.angular.z==m.pose.pose.position.x==m.pose.pose.position.y==0 for m in msgs['odom'])
 gz=statistics.mean(math.degrees(m.angular_velocity.z) for m in msgs['body']) if msgs['body'] else None
 report={'output_prefix':str(prefix),'reader_exit':p.returncode,'reader_status':{k:v for k,v in d.items() if k!='trace'},'messages':{k:len(v) for k,v in msgs.items()},'owners':owners,'strict_stamps':stamps_good,'body_raw_stamp_z_preserved':pair_good,'odom_static_zero':zero,'body_z_mean_deg_s':gz,'age_min_max_s':[min(ages),max(ages)] if ages else None,'motor_commands_sent':False,'tf_published':False}
 report['pass']=p.returncode==0 and d['fault'] is None and len(msgs['odom'])>200 and len(msgs['body'])>1000 and all(stamps_good.values()) and pair_good and zero and abs(gz)<.02 and owners is not None and all(v==['stage0_unified_sensor_reader'] for v in owners.values())
finally:
 if p.poll() is None:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=5)
 log.close();n.destroy_node();rclpy.shutdown()
report['serial_owners_after']=subprocess.run(['fuser',c['serial_device']],capture_output=True,text=True).stdout.strip()
report['pass']=report['pass'] and not report['serial_owners_after']
Path(str(prefix)+'-summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
