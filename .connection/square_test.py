import subprocess,shlex,json
from pathlib import Path
remote=r"""
import os,time,math,json,signal,pathlib,subprocess
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
out=pathlib.Path('/tmp/rdk_square_20261113');out.mkdir(exist_ok=True)
rclpy.init();node=rclpy.create_node('bounded_square_test');latest={};history=[];segments=[];proc=None;log=None;pub=None
norm=lambda a:math.atan2(math.sin(a),math.cos(a))
def odom(m):
 q=m.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 latest['odom']={'t':time.monotonic(),'x':m.pose.pose.position.x,'y':m.pose.pose.position.y,'yaw':yaw,'v':m.twist.twist.linear.x,'w':m.twist.twist.angular.z};history.append(latest['odom'].copy())
def scan(m):
 allranges=[];front=[]
 for i,r in enumerate(m.ranges):
  if math.isfinite(r) and m.range_min<=r<=m.range_max:
   allranges.append(r)
   if abs(norm(m.angle_min+i*m.angle_increment))<math.radians(25):front.append(r)
 latest['scan']={'t':time.monotonic(),'front':min(front) if front else math.inf,'around':min(allranges) if allranges else 0,'valid':len(allranges)}
subs=[node.create_subscription(Odometry,'/odom',odom,10),node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)]
def spin():rclpy.spin_once(node,timeout_sec=0.02)
def send(v=0.,w=0.):
 m=Twist();m.linear.x=float(v);m.angular.z=float(w);pub.publish(m)
def health(turn=False):
 now=time.monotonic()
 assert now-latest['odom']['t']<0.35,'odometry stale'
 assert now-latest['scan']['t']<0.5,'scan stale'
 assert latest['scan']['valid']>100,'too few valid lidar points'
 assert latest['scan']['around']>0.20,'obstacle within turn envelope'
 if not turn:assert latest['scan']['front']>0.25,'front obstacle closer than 0.25m'
 assert abs(latest['odom']['v'])<0.15,'unexpected linear speed'
 assert node.count_publishers('/cmd_vel_square')==1,'unexpected velocity publisher'
 assert proc.poll() is None,'bringup exited'
def stop():
 start=time.monotonic();last=0
 while time.monotonic()-start<2:
  if time.monotonic()-last>=0.05:send();last=time.monotonic()
  spin()
 recent=[x for x in history if x['t']>time.monotonic()-0.4]
 assert len(recent)>=5 and all(abs(x['v'])<0.002 and abs(x['w'])<0.02 for x in recent[-5:]),'wheel stop not confirmed'
status='aborted';error=None
try:
 for _ in range(20):spin()
 assert node.count_publishers('/cmd_vel_square')==0,'command topic occupied'
 assert not subprocess.run(['fuser','/dev/ttyUSB0'],capture_output=True).stdout.strip(),'serial occupied'
 log=open(out/'bringup.log','w');proc=subprocess.Popen(['ros2','launch','originbot_navigation','slam_bringup.launch.py','use_key_control:=false','use_ekf:=false','cmd_vel_topic:=/cmd_vel_square'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 pub=node.create_publisher(Twist,'/cmd_vel_square',10)
 deadline=time.monotonic()+20
 while time.monotonic()<deadline:
  spin()
  if 'odom' in latest and 'scan' in latest and pub.get_subscription_count()==1:break
 else:raise RuntimeError('sensor or command subscription startup timeout')
 health();stop();initial=latest['odom'].copy();print('PREFLIGHT_OK',flush=True)
 for side in range(4):
  start=latest['odom'].copy();t=time.monotonic();last=0;print('STRAIGHT '+str(side+1),flush=True)
  while True:
   spin();health();cur=latest['odom'];dist=math.hypot(cur['x']-start['x'],cur['y']-start['y'])
   if dist>=0.49:break
   assert time.monotonic()-t<18,'straight timed out'
   assert abs(norm(cur['yaw']-start['yaw']))<0.35,'straight heading drift exceeds 20deg'
   if time.monotonic()-last>=0.05:send(0.05,0);last=time.monotonic()
  stop();segments.append({'type':'straight','side':side+1,'distance_odom_m':math.hypot(latest['odom']['x']-start['x'],latest['odom']['y']-start['y']),'elapsed_sec':time.monotonic()-t,'end':latest['odom'].copy()})
  start=latest['odom'].copy();t=time.monotonic();last=0;print('LEFT_TURN '+str(side+1),flush=True)
  while True:
   spin();health(True);cur=latest['odom'];angle=norm(cur['yaw']-start['yaw'])
   if angle>=math.pi/2-0.06:break
   assert angle>-.15,'turning in wrong direction'
   assert time.monotonic()-t<8,'turn timed out'
   assert math.hypot(cur['x']-start['x'],cur['y']-start['y'])<0.08,'turn translated more than 8cm'
   if time.monotonic()-last>=0.05:send(0,0.9);last=time.monotonic()
  stop();segments.append({'type':'turn','side':side+1,'angle_odom_deg':math.degrees(norm(latest['odom']['yaw']-start['yaw'])),'elapsed_sec':time.monotonic()-t,'end':latest['odom'].copy()})
 status='completed';final=latest['odom'].copy();result={'status':status,'segments':segments,'closure_odom_m':math.hypot(final['x']-initial['x'],final['y']-initial['y']),'heading_error_odom_deg':math.degrees(norm(final['yaw']-initial['yaw']))}
except Exception as e:
 error=str(e);result={'status':'aborted','reason':error,'segments':segments,'last_odom':latest.get('odom'),'last_scan':latest.get('scan')}
finally:
 if pub is not None:
  try:stop();result['stop_confirmed']=True
  except Exception as e:result['stop_confirmed']=False;result['stop_error']=str(e)
 if proc is not None and proc.poll() is None:
  os.killpg(proc.pid,signal.SIGINT)
  try:proc.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 if log:log.close()
 (out/'odom_trace.json').write_text(json.dumps(history));(out/'result.json').write_text(json.dumps(result,indent=2));print('RESULT '+json.dumps(result),flush=True)
 node.destroy_node();rclpy.shutdown()
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/bluesea2/install/setup.bash && python3 -u -'
p=subprocess.Popen(['ssh','-o','BatchMode=yes','rdkx5','sudo -n bash -c '+shlex.quote(env)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
p.stdin.write(remote);p.stdin.close();lines=[]
for line in p.stdout:
 print(line,end='',flush=True);lines.append(line)
p.wait();Path('.connection/logs/2026-11-13-square-test.log').write_text(''.join(lines),encoding='utf-8');raise SystemExit(p.returncode)
