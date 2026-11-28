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
from rclpy.time import Time
rclpy.init();node=rclpy.create_node('stationary_mapping_verification')
for _ in range(20):rclpy.spin_once(node,timeout_sec=0.1)
assert node.count_publishers('/cmd_vel_manual')==0,'manual command publisher exists'
assert node.count_publishers('/cmd_vel')==0,'velocity command publisher exists'
assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip(),'serial port in use'
assert not any(n in ('originbot_base','slam_toolbox','bluesea_node') for n in node.get_node_names()),'existing mapping nodes'
a=subprocess.check_output(['ip','-4','addr','show','dev','eth0'],text=True)
if '192.168.158.15/' not in a:subprocess.run(['ip','addr','add','192.168.158.15/24','dev','eth0'],check=True)
assert subprocess.run(['ping','-c','2','-W','1','192.168.158.98'],capture_output=True).returncode==0,'radar unreachable'
out=pathlib.Path('/tmp/rdk_mapping_shutdown_fix');out.mkdir(exist_ok=True)
log=open(out/'slam.log','w');proc=subprocess.Popen(['ros2','launch','originbot_navigation','slam_bringup.launch.py','use_key_control:=false','use_ekf:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
result={'launcher_pid':proc.pid};stats={'scan':[],'odom':[]};maps=[];scans=[];vel=[]
buf=Buffer();listener=TransformListener(buf,node)
def scan(m):stats['scan'].append(time.monotonic());scans.append((m.header.stamp,m.header.frame_id))
def odom(m):stats['odom'].append(time.monotonic());vel.append([m.twist.twist.linear.x,m.twist.twist.angular.z])
subs=[node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data),node.create_subscription(Odometry,'/odom',odom,10),node.create_subscription(OccupancyGrid,'/map',lambda m:maps.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))]
try:
 start=time.monotonic()
 while time.monotonic()-start<30:
  rclpy.spin_once(node,timeout_sec=0.05)
  assert proc.poll() is None,'launch process exited'
  assert node.count_publishers('/cmd_vel_manual')==0,'unexpected manual velocity publisher'
 rates={k:{'count':len(v),'hz':(len(v)-1)/(v[-1]-v[0]) if len(v)>1 else None} for k,v in stats.items()}
 tfok=0;tferrors=[]
 for stamp,frame in scans[-150:-10]:
  try:buf.lookup_transform('odom',frame,Time.from_msg(stamp));tfok+=1
  except Exception as e:tferrors.append(str(e))
 chain={}
 for target,source in [('map','odom'),('odom','base_footprint'),('base_footprint','laser_link')]:
  try:buf.lookup_transform(target,source,Time());chain[target+'->'+source]=True
  except Exception as e:chain[target+'->'+source]=str(e)
 result.update(rates=rates,tf_delayed_success=tfok,tf_delayed_tested=len(scans[-150:-10]),tf_errors=tferrors[:3],tf_chain=chain,nonzero_odom=sum(abs(x)>0.001 or abs(z)>0.001 for x,z in vel),manual_publishers=node.count_publishers('/cmd_vel_manual'),map={'width':maps[-1].info.width,'height':maps[-1].info.height,'resolution':maps[-1].info.resolution,'known':sum(x>=0 for x in maps[-1].data)} if maps else None)
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 log.close();node.destroy_node();rclpy.shutdown()
text=(out/'slam.log').read_text(errors='replace')
result['queue_full_lines']=[x for x in text.splitlines() if 'queue is full' in x]
result['warnings_errors']=[x for x in text.splitlines() if 'WARN' in x or 'ERROR' in x][:20]
result['log_tail']=text.splitlines()[-20:]
result['base_clean_exit']='[INFO] [originbot_base-3]: process has finished cleanly' in text
result['terminate']='terminate called' in text
result['serial_shutdown_errors']=[x for x in text.splitlines() if 'Serial read IOException' in x or 'Attempting to reconnect' in x]
(out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/bluesea2/install/setup.bash && python3 -'
r=subprocess.run(['ssh','-o','BatchMode=yes','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=remote,text=True,capture_output=True,timeout=65)
Path('.connection/logs/2026-11-09-mapping-after-shutdown-fix.json').write_text(json.dumps({'exit_code':r.returncode,'stdout':r.stdout,'stderr':r.stderr},ensure_ascii=False,indent=2),encoding='utf-8')
print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
