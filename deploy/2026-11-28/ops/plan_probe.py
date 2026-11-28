#!/usr/bin/env python3
"""Probe Smac planning to several goals, timing each attempt."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

rclpy.init()
node = Node('plan_probe')
buf = Buffer()
TransformListener(buf, node)
ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
while not ac.wait_for_server(timeout_sec=10):
    print('waiting for planner...')
    time.sleep(1)

pose = None
yaw = 0.0
t0 = time.monotonic()
while time.monotonic() - t0 < 5:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        tf = buf.lookup_transform('map', 'base_link', Time())
        pose = (tf.transform.translation.x, tf.transform.translation.y)
        q = tf.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        break
    except Exception:
        pass
print('start', pose, 'yaw deg', round(math.degrees(yaw), 1))

goals = []
if pose:
    goals = [
        ('ahead0.4', pose[0] + 0.4*math.cos(yaw), pose[1] + 0.4*math.sin(yaw), yaw),
        ('ahead1.0', pose[0] + 1.0*math.cos(yaw), pose[1] + 1.0*math.sin(yaw), yaw),
        ('y+0.6', pose[0], pose[1] + 0.6, yaw),
        ('console', 0.64, 1.80, 0.0),
    ]

for name, gx, gy, gyaw in goals:
    goal = ComputePathToPose.Goal()
    goal.goal.header.frame_id = 'map'
    goal.goal.header.stamp = node.get_clock().now().to_msg()
    goal.goal.pose.position.x = float(gx)
    goal.goal.pose.position.y = float(gy)
    goal.goal.pose.orientation.z = math.sin(gyaw/2)
    goal.goal.pose.orientation.w = math.cos(gyaw/2)
    goal.planner_id = 'GridBased'
    t = time.monotonic()
    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    handle = fut.result()
    if handle is None or not handle.accepted:
        print(name, 'send failed/accepted=', handle and handle.accepted,
              'raw=', handle)
        continue
    rf = handle.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=30)
    res = rf.result()
    dt = time.monotonic() - t
    n = len(res.result.path.poses) if res else 0
    print('%-9s -> (%.2f,%.2f) status=%s poses=%d %.2fs' %
          (name, gx, gy, res.status if res else None, n, dt))

node.destroy_node()
rclpy.shutdown()
