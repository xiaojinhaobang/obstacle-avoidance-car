#!/usr/bin/env python3
"""Diagnose why Smac finds no path to the console goal (read-only)."""
import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import time

gx, gy = float(sys.argv[1]), float(sys.argv[2])

rclpy.init()
node = Node('plan_diag')
buf = Buffer()
TransformListener(buf, node)
ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')

pose = None
t0 = time.monotonic()
while time.monotonic() - t0 < 5:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        tf = buf.lookup_transform('map', 'base_link', Time())
        pose = (tf.transform.translation.x, tf.transform.translation.y)
        break
    except Exception:
        pass
print('robot map pose:', pose)

# heading
try:
    tf = buf.lookup_transform('map', 'base_link', Time())
    q = tf.transform.rotation
    import math as _m
    print('robot yaw deg:', round(_m.degrees(_m.atan2(2*(q.w*q.z + q.x*q.y),
          1 - 2*(q.y*q.y + q.z*q.z))), 1))
except Exception:
    pass

if not ac.wait_for_server(timeout_sec=10):
    print('action server not available')
    sys.exit(1)

goal = ComputePathToPose.Goal()
goal.goal.header.frame_id = 'map'
goal.goal.header.stamp = node.get_clock().now().to_msg()
goal.goal.pose.position.x = gx
goal.goal.pose.position.y = gy
goal.goal.pose.orientation.w = 1.0
goal.planner_id = 'GridBased'
fut = ac.send_goal_async(goal)
rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
handle = fut.result()
print('goal accepted:', handle.accepted if handle else None)
if handle and handle.accepted:
    rf = handle.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=20)
    res = rf.result()
    print('status:', res.status if res else None)
    if res and res.result.path.poses:
        print('path poses:', len(res.result.path.poses))
    else:
        print('no path')

# global costmap snapshot
cm = None
def on_cm(msg):
    global cm
    cm = msg
sub = node.create_subscription(OccupancyGrid, '/global_costmap/costmap', on_cm, 1)
t0 = time.monotonic()
while cm is None and time.monotonic() - t0 < 8:
    rclpy.spin_once(node, timeout_sec=0.2)
if cm is None:
    print('no costmap')
    sys.exit(0)
print('costmap', cm.info.width, cm.info.height, 'origin',
      cm.info.origin.position.x, cm.info.origin.position.y)
res = cm.info.resolution
ox = cm.info.origin.position.x
oy = cm.info.origin.position.y

def val(x, y):
    c = int((x - ox) / res)
    r = cm.info.height - 1 - int((y - oy) / res)
    if 0 <= r < cm.info.height and 0 <= c < cm.info.width:
        return cm.data[r * cm.info.width + c]
    return 'OUT'

if pose:
    print('straight-line samples start -> goal:')
    line = []
    for i in range(0, 21):
        t = i / 20.0
        x = pose[0] + (gx - pose[0]) * t
        y = pose[1] + (gy - pose[1]) * t
        line.append((round(x, 2), round(y, 2), val(x, y)))
    print('  ', line)

for nm, (x, y) in [('start', pose), ('goal', (gx, gy))]:
    if x is None:
        continue
    print(nm, (round(x, 3), round(y, 3)), 'cost', val(x, y))
    # local window summary
    c = int((x - ox) / res); r = cm.info.height - 1 - int((y - oy) / res)
    win = []
    for rr in range(r - 2, r + 3):
        for cc in range(c - 2, c + 3):
            if 0 <= rr < cm.info.height and 0 <= cc < cm.info.width:
                win.append(cm.data[rr * cm.info.width + cc])
    if win:
        print('  5x5 costs: max', max(win), 'min', min(win), 'lethal(>=253)',
              sum(1 for v in win if v >= 253))
node.destroy_node()
rclpy.shutdown()
