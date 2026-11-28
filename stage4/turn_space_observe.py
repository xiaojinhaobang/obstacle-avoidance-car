import math,time,json,rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n=rclpy.create_node('turn_space_observer'); scans=[]
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
end=time.monotonic()+10
while len(scans)<20 and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
if len(scans)<20:raise RuntimeError('insufficient scans')
results={}
for fwd in (0.05,0.10):
 for deg in (10,20,30,45):
  best=(100,None)
  for s in scans:
   for i,d in enumerate(s.ranges):
    if not math.isfinite(d) or not s.range_min<=d<s.range_max: continue
    a=s.angle_min+i*s.angle_increment; x=.035+d*math.cos(a); y=d*math.sin(a)
    for j in range(deg+1):
     t=math.radians(j); dx=x-fwd; xx=math.cos(t)*dx-math.sin(t)*y; yy=math.sin(t)*dx+math.cos(t)*y
     dist=math.hypot(max(abs(xx)-.1325,0),max(abs(yy)-.0915,0))
     if dist<best[0]:best=(dist,[x,y,j])
  results[f'{fwd:.2f}_{deg}']=best
print(json.dumps({'frames':len(scans),'static_endpoint_only':True,'rect_half_m':[.1325,.0915],'forward_then_in_place_right':results}))
