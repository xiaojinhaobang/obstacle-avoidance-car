#!/usr/bin/env python3
"""No-motion NavigateToPose preflight for the console navigation stack.

Sends one goal, records what Nav2 plans and commands, and verifies that the
nav_manager safety gate forwards only zeros to the base bridge and that the
chassis does not move. Cancels the goal at the end and writes a JSON report.

Usage:
  python3 nav_preflight.py OUT.json X Y [YAW_DEG] [--seconds 8]
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String


class Preflight(Node):
    def __init__(self, goal_xy, yaw_rad, seconds):
        super().__init__('nav_console_preflight')
        self.goal_xy = goal_xy
        self.yaw_rad = yaw_rad
        self.seconds = seconds
        self.plan_count = 0
        self.plan_last = None
        self.cmd_count = 0
        self.cmd_peak = 0.0
        self.guard_count = 0
        self.guard_peak = 0.0
        self.odom0 = None
        self.odom_last = None
        self.odom_samples = 0
        self.statuses = []
        self.errors = []

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav/cancel', 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(Twist, '/cmd_vel_imu_commissioning', self.on_guard, 50)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(String, '/nav/status', self.on_status, 10)

    def on_plan(self, msg):
        self.plan_count += 1
        if msg.poses:
            self.plan_last = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                              for p in msg.poses]

    def on_cmd(self, msg):
        self.cmd_count += 1
        self.cmd_peak = max(self.cmd_peak, abs(msg.linear.x), abs(msg.angular.z))

    def on_guard(self, msg):
        self.guard_count += 1
        self.guard_peak = max(self.guard_peak, abs(msg.linear.x), abs(msg.angular.z))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_samples += 1
        if self.odom0 is None:
            self.odom0 = (p.x, p.y)
        self.odom_last = (p.x, p.y)

    def on_status(self, msg):
        try:
            self.statuses.append(json.loads(msg.data))
        except Exception:
            self.errors.append('bad_status_json')
        if len(self.statuses) > 40:
            self.statuses = self.statuses[-40:]

    def send_goal(self):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = self.goal_xy[0]
        msg.pose.position.y = self.goal_xy[1]
        msg.pose.orientation.z = math.sin(self.yaw_rad / 2)
        msg.pose.orientation.w = math.cos(self.yaw_rad / 2)
        self.goal_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw_deg', type=float, nargs='?', default=0.0)
    parser.add_argument('--seconds', type=float, default=8.0)
    args, _ = parser.parse_known_args()

    rclpy.init(args=[])
    node = Preflight((args.x, args.y), math.radians(args.yaw_deg), args.seconds)

    # Let subscriptions connect before publishing.
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.send_goal()
    started = time.monotonic()
    while time.monotonic() - started < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.cancel_pub.publish(Empty())
    t_cancel = time.monotonic()
    while time.monotonic() - t_cancel < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    states = [s.get('nav_state') for s in node.statuses]
    reasons = [s.get('zero_reason') for s in node.statuses]
    odom_delta = (None if node.odom0 is None or node.odom_last is None
                  else math.dist(node.odom0, node.odom_last))
    report = {
        'goal_xy': [args.x, args.y],
        'yaw_deg': args.yaw_deg,
        'seconds': args.seconds,
        'plan_count': node.plan_count,
        'plan_points': 0 if node.plan_last is None else len(node.plan_last),
        'plan_last': None if node.plan_last is None else node.plan_last[-5:],
        'cmd_count': node.cmd_count,
        'cmd_peak_abs': node.cmd_peak,
        'guard_count': node.guard_count,
        'guard_peak_abs': node.guard_peak,
        'odom_samples': node.odom_samples,
        'odom_delta_m': odom_delta,
        'nav_states': sorted(set(s for s in states if s)),
        'zero_reasons': sorted(set(r for r in reasons if r)),
        'last_status': node.statuses[-1] if node.statuses else None,
        'errors': node.errors,
        'checks': {
            'plan_received': node.plan_count > 0,
            'controller_commanded': node.cmd_peak > 0.001,
            'gate_only_zeros': node.guard_count > 0 and node.guard_peak == 0.0,
            'chassis_did_not_move': odom_delta is not None and odom_delta < 1e-4,
            'nav_state_seen': bool(states),
        },
    }
    report['passed'] = all(report['checks'].values())
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=2)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
