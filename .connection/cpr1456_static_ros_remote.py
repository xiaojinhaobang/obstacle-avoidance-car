import subprocess,time,json,signal,os,math,statistics
from pathlib import Path
import rclpy
from sensor_msgs.msg import Imu
root=Path('/root/navigation_validation');prefix=root/'logs'/('cpr1456-static-'+str(time.time_ns()));prefix.parent.mkdir(exist_ok=True)
rclpy.init();n=rclpy.create_node('cpr1456_static_ros_check');msgs=[];ages=[]
def receive(m):
 msgs.append(m);ages.append(n.get_clock().now().nanoseconds*1e-9-m.header.stamp.sec-m.header.stamp.nanosec*1e-9)
sub=n.create_subscription(Imu,'/imu/data_raw',receive,1000)
end=time.monotonic()+1
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
assert n.count_publishers('/imu/data_raw')==0,'existing IMU publisher'
log=open(str(prefix)+'-source.log','w')
cmd='source /opt/ros/humble/setup.bash && exec python3 -u /root/navigation_validation/stage0/timed_yaw_observe.py --facts /root/navigation_validation/stage0/timed_candidate_facts.yaml --output-prefix '+str(prefix)+' --seconds 10 --baseline-seconds 5 --ros'
p=subprocess.Popen(['bash','-c',cmd],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 end=time.monotonic()+45
 while p.poll() is None and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 if p.poll() is None:raise TimeoutError('bounded static check timeout')
 for i in range(5):rclpy.spin_once(n,timeout_sec=.02)
 d=json.loads(Path(str(prefix)+'-result.json').read_text())
 stamps=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in msgs]
 enc=d['encoder'];gaps=[[a[3],b[3]] for a,b in zip(enc,enc[1:]) if (b[3]-a[3])%256!=1]
 result={'output_prefix':str(prefix),'reader_exit':p.returncode,'reader_fault':d['fault'],'ros_messages':len(msgs),'ros_frame_ids':sorted({m.header.frame_id for m in msgs}),'stamps_strictly_increasing':all(b>a for a,b in zip(stamps,stamps[1:])) if len(stamps)>1 else False,'ros_frequency_hz':(len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps)>1 else None,'z_mean_deg_s':statistics.mean(math.degrees(m.angular_velocity.z) for m in msgs) if msgs else None,'ros_age_min_max_s':[min(ages),max(ages)] if ages else None,'encoder_frames':len(enc),'encoder_nonzero_frames':sum(bool(x[1] or x[2]) for x in enc),'encoder_sequence_gaps':gaps,'discarded_bytes':d['discarded_bytes'],'counts_per_revolution':1456,'motor_commands_sent':False,'tf_published':False,'scope':'10-second post-baseline static ROS stream check after cold restart; no physical geometry or motion validation'}
 result['pass']=p.returncode==0 and d['fault'] is None and len(msgs)>800 and result['stamps_strictly_increasing'] and abs(result['z_mean_deg_s'])<.02 and not gaps and not result['encoder_nonzero_frames']
finally:
 if p.poll() is None:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=5)
 log.close();n.destroy_node();rclpy.shutdown()
result['serial_owners_after']=subprocess.run(['fuser','/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'],capture_output=True,text=True).stdout.strip()
Path(str(prefix)+'-summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
