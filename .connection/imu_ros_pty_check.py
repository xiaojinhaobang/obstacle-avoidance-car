import subprocess,shlex,json
from pathlib import Path
remote=r"""
import os,pty,time,subprocess,signal,json,struct,math
import rclpy
from sensor_msgs.msg import Imu
rclpy.init();node=rclpy.create_node('imu_raw_unit_observer');samples=[]
sub=node.create_subscription(Imu,'/imu/data_raw',lambda m:samples.append(m),10)
master,slave=pty.openpty();path=os.ttyname(slave);log=open('/tmp/icm_ros_pty.log','w')
proc=subprocess.Popen(['/root/imu_integration_ws/install/originbot_base/lib/originbot_base/originbot_base','--ros-args','-p','port_name:='+path.removeprefix('/dev/'),'-p','use_imu:=true','-p','imu_raw_mode:=true','-p','imu_accel_range_g:=2.0','-p','imu_gyro_range_dps:=500.0','-p','imu_frame_id:=icm40607_link','-p','auto_stop_on:=false','-r','cmd_vel:=/cmd_vel_imu_commissioning'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=0.01)
  assert proc.poll() is None,'candidate node exited'
def send(id,values,corrupt=False):
 data=struct.pack('<hhh',*values);check=sum(data)%256
 os.write(master,bytes([0x55,id,6])+data+bytes([check^1 if corrupt else check,0xbb]))
result={}
try:
 spin(2)
 for _ in range(3):send(4,[0,0,-5898]);spin(0.05)
 assert not samples,'gyro alone must not fabricate acceleration'
 send(3,[0,0,16384]);spin(0.08);send(4,[0,0,-5898]);spin(0.1)
 assert not samples,'stale acceleration must not publish paired sample'
 send(3,[-16384,8192,16384]);send(4,[0,0,-5898],True);spin(0.05)
 assert not samples,'bad checksum must not publish'
 for _ in range(6):
  send(3,[-16384,8192,16384]);send(4,[0,0,-5898]);spin(0.03)
 assert len(samples)>=3,'too few valid IMU messages'
 m=samples[-1];a=m.linear_acceleration;w=m.angular_velocity
 assert abs(a.x+9.80665)<1e-5 and abs(a.y-4.903325)<1e-5 and abs(a.z-9.80665)<1e-5
 assert abs(w.z-math.radians(-5898*500/32768))<1e-6
 assert m.orientation_covariance[0]==-1 and m.header.frame_id=='icm40607_link'
 result={'passed':True,'valid_messages':len(samples),'accel_m_s2':[a.x,a.y,a.z],'gyro_rad_s':[w.x,w.y,w.z],'orientation_covariance_0':m.orientation_covariance[0],'tests':['gyro-only rejection','stale pair rejection','bad checksum rejection','signed scaling','orientation unavailable'],'frame_id':m.header.frame_id}
finally:
 proc.send_signal(signal.SIGINT)
 try:result['node_exit_code']=proc.wait(timeout=6)
 except subprocess.TimeoutExpired:proc.kill();proc.wait();result['node_exit_code']='forced kill'
 log.close();os.close(master);os.close(slave);node.destroy_node();rclpy.shutdown()
print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/imu_integration_ws/install/setup.bash && python3 -'
r=subprocess.run(['ssh','-o','ConnectTimeout=6','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=remote,text=True,capture_output=True,timeout=25)
Path('.connection/logs/2026-11-15-imu-ros-pty.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},indent=2),encoding='utf-8');print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
