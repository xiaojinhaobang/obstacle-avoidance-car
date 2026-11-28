#!/usr/bin/env python3
"""Short diagnostic: send one goal while recording plan and raw commands."""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Empty, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self):
        super().__init__('rpp_probe')
        self.plan = None
        self.plan_count = 0
        self.cmds = []
        self.guard_samples = []
        self.pose = None
        self.nav = {}
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav/cancel', 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(Twist, '/cmd_vel_imu_commissioning', self.on_guard, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 20)
        self.create_subscription(String, '/nav/status', self.on_nav, 10)

    def on_plan(self, m):
        self.plan = m
        self.plan_count += 1

    def on_cmd(self, m):
        self.cmds.append((m.linear.x, m.angular.z))

    def on_guard(self, m):
        self.guard_samples.append((m.linear.x, m.angular.z))

    def on_pose(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_nav(self, m):
        try:
            self.nav = json.loads(m.data)
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('x', type=float)
    ap.add_argument('y', type=float)
    ap.add_argument('seconds', type=float, nargs='?', default=6.0)
    ap.add_argument('yaw_deg', type=float, nargs='?', default=0.0)
    args, _ = ap.parse_known_args()
    rclpy.init(args=[])
    n = Probe()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        rclpy.spin_once(n, timeout_sec=0.05)
    start = n.pose
    g = PoseStamped()
    g.header.frame_id = 'map'
    g.header.stamp = n.get_clock().now().to_msg()
    g.pose.position.x = args.x
    g.pose.position.y = args.y
    g.pose.orientation.z = math.sin(math.radians(args.yaw_deg) / 2)
    g.pose.orientation.w = math.cos(math.radians(args.yaw_deg) / 2)
    n.goal_pub.publish(g)
    t1 = time.monotonic()
    while time.monotonic() - t1 < args.seconds:
        rclpy.spin_once(n, timeout_sec=0.02)
    n.cancel_pub.publish(Empty())
    t2 = time.monotonic()
    while time.monotonic() - t2 < 1.5:
        rclpy.spin_once(n, timeout_sec=0.05)

    def stats(vals):
        if not vals:
            return {}
        xs = [v[0] for v in vals]
        ws = [v[1] for v in vals]
        from collections import Counter
        return {
            'n': len(vals),
            'vx_min': round(min(xs), 4), 'vx_max': round(max(xs), 4),
            'wz_min': round(min(ws), 4), 'wz_max': round(max(ws), 4),
            'vx_common': Counter(round(x, 4) for x in xs).most_common(5),
            'wz_common': Counter(round(w, 4) for w in ws).most_common(5),
            'nonzero_linear': sum(1 for x in xs if abs(x) > 1e-4),
        }

    out = {
        'goal': [args.x, args.y, args.yaw_deg],
        'start_pose': None if start is None else [round(v, 4) for v in start],
        'end_pose': None if n.pose is None else [round(v, 4) for v in n.pose],
        'plan_count': n.plan_count,
        'plan_points': 0 if n.plan is None else len(n.plan.poses),
        'plan_first': ([] if n.plan is None else
                       [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                        for p in n.plan.poses[:10]]),
        'cmd': stats(n.cmds),
        'guard': stats(n.guard_samples),
        'nav_state': n.nav.get('nav_state'),
        'nav_reason': n.nav.get('zero_reason'),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
