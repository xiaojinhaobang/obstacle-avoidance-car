import json,time,rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n=rclpy.create_node('capture_localization_scan'); scans=[]
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
t=time.monotonic()+10
while len(scans)<5 and time.monotonic()<t:rclpy.spin_once(n,timeout_sec=.1)
if len(scans)<5:raise RuntimeError('insufficient scans')
s=scans[-1]
with open('/tmp/codex-global-scan.json','w') as f:json.dump({'stamp':[s.header.stamp.sec,s.header.stamp.nanosec],'angle_min':s.angle_min,'angle_increment':s.angle_increment,'range_min':s.range_min,'range_max':s.range_max,'ranges':list(s.ranges)},f)
print('captured',len(scans),len(s.ranges))