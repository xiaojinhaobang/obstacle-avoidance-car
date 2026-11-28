"""Check a 25 cm straight candidate on an already running stationary ROS graph."""
import argparse
import json
import math
import time
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rclpy.time import Time
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
from pathlib import Path
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('output', type=Path, help='Directory containing same-session localization.json')
parser.add_argument('--candidate-speed', type=float, choices=(.05, .08), default=.05,
                    help='Record a speed for review; this tool publishes no motion commands')
args = parser.parse_args()
out = args.output
loc=json.loads((out/'localization.json').read_text())
m=loc['median_hit_fraction']
if (m['amcl'] < .8 or m['amcl'] - max(m['offset_0_5m_x'], m['offset_0_5rad_yaw']) < .2
        or loc['velocity_publishers'] != 0):
    raise SystemExit('Static localization gates failed')
rclpy.init()
n=rclpy.create_node('static_short_check')
tf=Buffer()
listener=TransformListener(tf,n)
live=[];grid=[];scans=[]
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Costmap,'/global_costmap/costmap_raw',live.append,q)
n.create_subscription(OccupancyGrid,'/map',grid.append,q)
n.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
def wait(f,t=8):
    end=time.monotonic()+t
    while not f() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    if not f():raise RuntimeError('Timed out waiting for live planner evidence')
wait(lambda: live and grid and len(scans) >= 5)
x,y,yaw=loc['amcl_xy_yaw_rad']
wait(lambda:len(scans)>=20 and tf.can_transform('map','laser_link',Time()))
c,s=math.cos(yaw),math.sin(yaw)
u,v=(c,s),(-s,c)
axes=((1,0),(0,1),u,v)
dot=lambda a,b:sum(i*j for i,j in zip(a,b))
cx,cy=x+.125*c,y+.125*s
def inspect(data,w,h,r,origin,blocked):
    ox,oy=origin.position.x,origin.position.y
    l,rr=math.floor((cx-.5-ox)/r),math.floor((cx+.5-ox)/r)
    b,top=math.floor((cy-.5-oy)/r),math.floor((cy+.5-oy)/r)
    if l<0 or b<0 or rr>=w or top>=h:raise RuntimeError('window outside grid')
    minimum=None; conflicts=[]
    for j in range(b,top+1):
        for i in range(l,rr+1):
            val=int(data[j*w+i])
            if not blocked(val):continue
            d=(ox+(i+.5)*r-cx,oy+(j+.5)*r-cy)
            gap=max(abs(dot(d,k))-.2875*abs(dot(u,k))-.1215*abs(dot(v,k))-r/2*sum(map(abs,k)) for k in axes)
            rec=[gap,i,j,val]
            if minimum is None or rec<minimum:minimum=rec
            if gap<=0:conflicts.append(rec)
    return {'pass':not conflicts,'nearest':minimum,'conflicts':conflicts}
g=grid[-1].info
m=live[-1].metadata
static=inspect(grid[-1].data,g.width,g.height,g.resolution,g.origin,lambda z:z!=0)
cost=inspect(live[-1].data,m.size_x,m.size_y,m.resolution,m.origin,lambda z:z>=254)
trans=tf.lookup_transform('base_link','laser_link',Time()).transform
q=trans.rotation
angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
dist=[]
for scan in scans[-20:]:
    for i,d in enumerate(scan.ranges):
        if not math.isfinite(d) or not scan.range_min<=d<=scan.range_max:continue
        a=angle+scan.angle_min+i*scan.angle_increment
        px=trans.translation.x+d*math.cos(a)
        py=trans.translation.y+d*math.sin(a)
        dist.append(math.hypot(max(abs(px-.125)-.2875,0),max(abs(py)-.1215,0)))
if not dist:
    raise RuntimeError('No valid laser returns')
report={'start':[x,y,yaw],'length_m':.25,'static':static,'live':cost,'scan_frames':20,'min_return_clearance_m':min(dist),'velocity_publishers':sum(n.count_publishers(t) for t in ('/cmd_vel','/cmd_vel_imu_commissioning'))}
report['candidate_speed_mps'] = args.candidate_speed
report['ideal_travel_time_s'] = .25 / args.candidate_speed
report['geometry_passed'] = static['pass'] and cost['pass'] and min(dist) > 0 and report['velocity_publishers'] == 0
report['dynamic_speed_validated'] = False
(out / 'straight-preflight.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report))
n.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if report['geometry_passed'] else 1)
