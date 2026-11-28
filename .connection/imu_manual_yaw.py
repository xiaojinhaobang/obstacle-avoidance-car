import subprocess,shlex
from pathlib import Path
code=r"""
import rclpy,time,subprocess,signal,json,math,pathlib,os
from sensor_msgs.msg import Imu
rclpy.init();n=rclpy.create_node('manual_imu_angle_observer');samples=[];angles=[0.,0.,0.];last=None;armed=False;bad_gaps=0
out=pathlib.Path('/tmp/imu_manual_yaw_20261115');out.mkdir(exist_ok=True)
def cb(m):
 global last,bad_gaps
 stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;w=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]
 if armed and last is not None:
  dt=stamp-last
  if 0<dt<0.05:
   for i in range(3):angles[i]+=w[i]*dt
  else:bad_gaps+=1
 last=stamp;samples.append([time.monotonic(),stamp,*w,*angles])
s=n.create_subscription(Imu,'/imu/data_raw',cb,10)
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip()
assert n.count_publishers('/cmd_vel_imu_commissioning')==0
log=open(out/'driver.log','w');p=subprocess.Popen(['ros2','launch','originbot_base','icm40607_calibrated.launch.py'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 deadline=time.monotonic()+15
 while len(samples)<80 and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=0.02)
 assert len(samples)>=80,'IMU startup timeout'
 assert all(abs(x[4])<0.03 for x in samples[-50:]),'not stationary at initial heading'
 angles[:]=[0.,0.,0.];armed=True;t=time.monotonic();last_report=t
 print('READY_ZERO_DEGREES',flush=True)
 while time.monotonic()-t<90:
  rclpy.spin_once(n,timeout_sec=0.02)
  assert p.poll() is None,'driver exited'
  assert samples and time.monotonic()-samples[-1][0]<0.5,'IMU stale'
  assert n.count_publishers('/cmd_vel_imu_commissioning')==0
  if time.monotonic()-last_report>=3:
   last_report=time.monotonic();state={'elapsed_sec':round(last_report-t,1),'angle_deg':[round(math.degrees(x),2) for x in angles],'gyro_z_deg_s':round(math.degrees(samples[-1][4]),3),'bad_gaps':bad_gaps}
   (out/'current.json').write_text(json.dumps(state));print(json.dumps(state),flush=True)
 result={'angle_deg':[math.degrees(x) for x in angles],'samples':len(samples),'bad_gaps':bad_gaps}
finally:
 if p.poll() is None:
  os.killpg(p.pid,signal.SIGINT)
  try:p.wait(timeout=7)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=4)
 log.close();(out/'samples.json').write_text(json.dumps(samples));n.destroy_node();rclpy.shutdown()
(out/'result.json').write_text(json.dumps(result));print('RESULT '+json.dumps(result),flush=True)
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/imu_integration_ws/install/setup.bash && python3 -u -'
p=subprocess.Popen(['ssh','-o','ConnectTimeout=6','rdkx5','sudo -n bash -c '+shlex.quote(env)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
p.stdin.write(code);p.stdin.close();lines=[]
for line in p.stdout:print(line,end='',flush=True);lines.append(line)
p.wait();Path('.connection/logs/2026-11-15-imu-manual-yaw.log').write_text(''.join(lines),encoding='utf-8');raise SystemExit(p.returncode)
