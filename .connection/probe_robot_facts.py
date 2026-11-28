import subprocess,json,shlex
from pathlib import Path
code=r"""
import os,subprocess,json,pathlib,glob,importlib.metadata,time
import rclpy
from ament_index_python.packages import get_package_share_directory

def cmd(args,timeout=8):
 try:
  p=subprocess.run(args,text=True,capture_output=True,timeout=timeout);return {'command':args,'exit_code':p.returncode,'stdout':p.stdout,'stderr':p.stderr}
 except subprocess.TimeoutExpired as e:return {'command':args,'error':'timeout','timeout_sec':timeout}
r={'hostname':os.uname().nodename,'architecture':os.uname().machine,'ros_distro':os.environ.get('ROS_DISTRO'),'ros2_cli_version':importlib.metadata.version('ros2cli'),'ros2_version_command':cmd(['ros2','--version']),'hardware_model':pathlib.Path('/proc/device-tree/model').read_text().strip(chr(0)),'os_release':pathlib.Path('/etc/os-release').read_text(),'topic_list':cmd(['ros2','topic','list','-t']),'node_list':cmd(['ros2','node','list']),'ip':cmd(['ip','-4','-brief','addr']),'tty_devices':glob.glob('/dev/tty*'),'serial_links':cmd(['ls','-l','/dev/serial/by-id/']),'dmesg_tty':cmd(['bash','-c','dmesg | grep tty | tail -n 25'])}
rclpy.init();n=rclpy.create_node('robot_facts_probe')
for i in range(40):rclpy.spin_once(n,timeout_sec=0.1)
r['graph']={'topics':n.get_topic_names_and_types(),'nodes':n.get_node_names_and_namespaces()}
r['endpoints']={}
for topic,types in r['graph']['topics']:
 if any(t in types for t in ['nav_msgs/msg/Odometry','sensor_msgs/msg/Imu','sensor_msgs/msg/LaserScan','tf2_msgs/msg/TFMessage']):
  r['endpoints'][topic]={'publishers':[{'node':x.node_name,'namespace':x.node_namespace,'type':x.topic_type} for x in n.get_publishers_info_by_topic(topic)],'subscribers':[{'node':x.node_name,'namespace':x.node_namespace,'type':x.topic_type} for x in n.get_subscriptions_info_by_topic(topic)]}
n.destroy_node();rclpy.shutdown()
r['node_details']={}
for name,ns in r['graph']['nodes']:
 if name=='robot_facts_probe':continue
 fqn=ns.rstrip('/')+'/'+name;r['node_details'][fqn]={'info':cmd(['ros2','node','info',fqn]),'parameters':cmd(['ros2','param','list',fqn])}
r['shares']={};r['files']={}
for package in ['originbot_base','originbot_navigation','bluesea2','robot_localization','nav2_bringup','nav2_regulated_pure_pursuit_controller','tf2_tools','slam_toolbox']:
 try:r['shares'][package]=get_package_share_directory(package)
 except Exception as e:r['shares'][package]={'error':str(e)}
paths=[
'/root/originbot-main/originbot_base/urdf/originbot.urdf',
'/root/originbot-main/originbot_base/launch/robot.launch.py',
'/root/imu_integration_ws/src/originbot_base/launch/icm40607_calibrated.launch.py',
'/root/imu_integration_ws/src/originbot_base/launch/icm40607_bias.yaml',
'/root/originbot-main/originbot_base/src/originbot_base.cpp',
'/root/originbot-main/originbot_base/include/originbot_base/originbot_base.h',
'/root/originbot-main/originbot_navigation/launch/slam_bringup.launch.py',
'/root/originbot-main/originbot_navigation/config/slam_toolbox.yaml',
'/root/originbot-main/originbot_navigation/launch/odom_ekf.launch.py',
'/root/bluesea2/install/bluesea2/share/bluesea2/params/udp_lidar.yaml']
for path in paths:
 p=pathlib.Path(path)
 if p.exists():r['files'][path]={'resolved':str(p.resolve()),'content':p.read_text(errors='replace')}
 else:r['files'][path]={'error':'not found'}
# Sample only existing live sensor/TF topics. Do not launch or alter nodes.
r['samples']={};r['rates']={}
for topic,types in r['graph']['topics']:
 if any(t in types for t in ['nav_msgs/msg/Odometry','sensor_msgs/msg/Imu','sensor_msgs/msg/LaserScan','tf2_msgs/msg/TFMessage']):
  r['samples'][topic]=cmd(['ros2','topic','echo',topic,'--once'],4)
  if 'tf2_msgs/msg/TFMessage' not in types:r['rates'][topic]=cmd(['ros2','topic','hz',topic],6)
if r['endpoints'].get('/tf',{}).get('publishers'):
 work=pathlib.Path('/tmp/robot_facts_tf');work.mkdir(exist_ok=True);r['view_frames']=cmd(['bash','-c','cd /tmp/robot_facts_tf && ros2 run tf2_tools view_frames'],12)
else:r['view_frames']={'status':'not_run_no_live_tf_publishers'}
print(json.dumps(r))
"""
env='source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source /root/originbot-main/install/setup.bash && source /root/bluesea2/install/setup.bash && source /root/imu_integration_ws/install/setup.bash && python3 -'
r=subprocess.run(['ssh','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote(env)],input=code,text=True,encoding='utf-8',capture_output=True,timeout=150)
Path('.connection/logs/2026-11-15-navigation-facts-raw.json').write_text(r.stdout,encoding='utf-8');Path('.connection/logs/2026-11-15-navigation-facts-probe.stderr').write_text(r.stderr,encoding='utf-8')
if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);print(json.dumps({k:d[k] for k in ['hostname','architecture','ros_distro','ros2_cli_version','hardware_model','graph','endpoints','ip','view_frames']},ensure_ascii=True));print('Full probe evidence saved')
