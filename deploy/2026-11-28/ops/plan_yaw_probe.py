#!/usr/bin/env python3
"""Same goal position, different goal yaws: does Smac care?"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

rclpy.init()
node = Node('plan_yaw_probe')
buf = Buffer()
TransformListener(buf, node)
ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
ac.wait_for_server(timeout_sec=10)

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
gx, gy = 0.64, 1.80
toward = math.atan2(gy - pose[1], gx - pose[0])
cases = [('robot_yaw', yaw), ('toward', toward), ('zero', 0.0), ('opposite', yaw + math.pi)]

for name, gyaw in cases:
    for trial in range(2):
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = node.get_clock().now().to_msg()
        goal.goal.pose.position.x = gx
        goal.goal.pose.position.y = gy
        goal.goal.pose.orientation.z = math.sin(gyaw / 2)
        goal.goal.pose.orientation.w = math.cos(gyaw / 2)
        goal.planner_id = 'GridBased'
        t = time.monotonic()
        fut = ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
        h = fut.result()
        if h is None or not h.accepted:
            print(name, trial, 'send fail')
            continue
        rf = h.get_result_async()
        rclpy.spin_until_future_complete(node, rf, timeout_sec=30)
        r = rf.result()
        print('%-9s yaw=%6.1f trial%d status=%s poses=%d %.2fs' %
              (name, math.degrees(gyaw), trial, r.status if r else None,
               len(r.result.path.poses) if r else 0, time.monotonic() - t))

node.destroy_node()
rclpy.shutdown()
