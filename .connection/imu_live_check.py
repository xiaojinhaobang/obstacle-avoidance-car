import subprocess,shlex,json
from pathlib import Path
code=r"""
import rclpy,time,subprocess,signal,json,pathlib
from sensor_msgs.msg import Imu
rclpy.init();n=rclpy.create_node('imu_static_check');received=[]
s=n.create_subscription(Imu,'/imu/data_raw',lambda m:received.append(m),10)
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip()
f=open('/tmp/imu_final_live.log','w');p=subprocess.Popen(['/root/imu_integration_ws/install/originbot_base/lib/originbot_base/originbot_base','--ros-args','-p','port_name:=serial/by-id/usb-1a86_USB_Serial-if00-port0','-p','use_imu:=true','-p','imu_raw_mode:=true','-p','imu_accel_range_g:=2.0','-p','imu_gyro_range_dps:=500.0','-p','imu_frame_id:=icm40607_link','-r','cmd_vel:=/cmd_vel_imu_commissioning'],stdout=f,stderr=subprocess.STDOUT)
try:
 start=time.monotonic()
 while time.monotonic()-start<10:
  rclpy.spin_once(n,timeout_sec=0.02)
  assert n.count_publishers('/cmd_vel_imu_commissioning')==0
 assert len(received)>500
finally:
 p.send_signal(signal.SIGINT);p.wait(timeout=6);f.close();n.destroy_node();rclpy.shutdown()
text=pathlib.Path('/tmp/imu_final_live.log').read_text(errors='replace')
result={'messages':len(received),'exit_code':p.returncode,'unknown_frame_errors':text.count('Frame ID Error'),'identity_log':[x for x in text.splitlines() if 'ICM40607 ready' in x],'model_warning':[x for x in text.splitlines() if 'Invalid chassis' in x]}
assert result['unknown_frame_errors']==0 and p.returncode==0
print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/imu_integration_ws/install/setup.bash && python3 -'
r=subprocess.run(['ssh','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=code,text=True,capture_output=True,timeout=25);print(r.stdout);print(r.stderr);Path('.connection/logs/2026-11-15-imu-final-live.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr}),encoding='utf-8');r.check_returncode()
