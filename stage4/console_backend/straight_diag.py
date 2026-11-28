#!/usr/bin/env python3
"""1 m straight-line diagnostic: enable, send a straight goal, record, stop.

Records amcl_pose, filtered odometry, cmd_vel, IMU yaw rate, plan and the
nav/bridge status, then cancels and disables.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Empty, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Diag(Node):
    def __init__(self):
        super().__init__('straight_diag')
        self.amcl = None
        self.odom = None
        self.cmd = (0.0, 0.0)
        self.gyro = 0.0
        self.gyro_count = 0
        self.gyro_sum = 0.0
        self.plan = 0
        self.nav = {}
        self.bridge = {}
        self.samples = []
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(String, '/nav/status', self.on_nav, 10)
        self.create_subscription(String, '/stage0/status', self.on_bridge, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.enable_pub = self.create_publisher(Bool, '/nav/enable', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav/cancel', 10)

    def on_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_odom(self, m):
        p = m.pose.pose
        t = m.twist.twist
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation), t.linear.x, t.angular.z)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def on_imu(self, m):
        self.gyro = m.angular_velocity.z
        self.gyro_sum += m.angular_velocity.z
        self.gyro_count += 1

    def on_plan(self, m):
        self.plan = len(m.poses)

    def on_nav(self, m):
        try:
            self.nav = json.loads(m.data)
        except Exception:
            pass

    def on_bridge(self, m):
        try:
            self.bridge = json.loads(m.data)
        except Exception:
            pass

    def gate(self):
        g = self.bridge.get('command_gate') or self.bridge.get('gate') or {}
        return g

    def gate_ready(self):
        g = self.gate()
        return g.get('state') == 'IDLE' and g.get('enabled') is True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--distance', type=float, default=1.0)
    ap.add_argument('--seconds', type=float, default=12.0)
    args, _ = ap.parse_known_args()
    rclpy.init(args=[])
    n = Diag()
    node = n

    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.amcl is None:
        print('NO AMCL POSE')
        return 1
    start = node.amcl
    enable = time.monotonic()
    node.enable_pub.publish(Bool(data=True))
    t1 = time.monotonic()
    ready = False
    while time.monotonic() - t1 < 8.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.gate_ready():
            ready = True
            break
    g = PoseStamped()
    g.header.frame_id = 'map'
    g.header.stamp = node.get_clock().now().to_msg()
    g.pose.position.x = start[0] + args.distance * math.cos(start[2])
    g.pose.position.y = start[1] + args.distance * math.sin(start[2])
    g.pose.orientation.z = math.sin(start[2] / 2)
    g.pose.orientation.w = math.cos(start[2] / 2)
    node.goal_pub.publish(g)
    t2 = time.monotonic()
    registered = False
    while time.monotonic() - t2 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if (node.nav.get('goal_active') is True
                and node.nav.get('nav_state') in ('SENDING', 'ACCEPTED')):
            registered = True
            break
    t2 = time.monotonic()
    while time.monotonic() - t2 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.amcl is not None and node.odom is not None:
            node.samples.append({
                't': round(time.monotonic() - t2, 3),
                'amcl': [round(v, 4) for v in node.amcl],
                'odom': [round(v, 4) for v in node.odom],
                'cmd': [round(v, 4) for v in node.cmd],
                'gyro_z': round(node.gyro, 5),
                'plan': node.plan,
            })
        if registered and node.nav.get('nav_state') in ('SUCCEEDED', 'ABORTED', 'CANCELED'):
            break
    node.cancel_pub.publish(Empty())
    node.enable_pub.publish(Bool(data=False))
    t3 = time.monotonic()
    while time.monotonic() - t3 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)

    # analysis: lateral deviation from the start line (amcl), map vs odom yaw
    sx, sy, syaw = start
    max_lat = 0.0
    end = node.amcl
    for s in node.samples:
        dx = s['amcl'][0] - sx
        dy = s['amcl'][1] - sy
        lat = abs(-math.sin(syaw) * dx + math.cos(syaw) * dy)
        max_lat = max(max_lat, lat)
    map_odom_yaw_start = None
    map_odom_yaw_end = None
    if node.samples:
        a = node.samples[0]
        b = node.samples[-1]
        map_odom_yaw_start = math.remainder(a['amcl'][2] - a['odom'][2], math.tau)
        map_odom_yaw_end = math.remainder(b['amcl'][2] - b['odom'][2], math.tau)
    gyro_mean = node.gyro_sum / node.gyro_count if node.gyro_count else None
    report = {
        'enabled_handshake': ready,
        'goal_registered': registered,
        'start_amcl': [round(v, 4) for v in start],
        'goal_xy': [round(g.pose.position.x, 4), round(g.pose.position.y, 4)],
        'distance_requested': args.distance,
        'nav_state': node.nav.get('nav_state'),
        'samples': len(node.samples),
        'max_lateral_m': round(max_lat, 4),
        'end_amcl': None if end is None else [round(v, 4) for v in end],
        'end_goal_distance_m': None if end is None else round(
            math.dist(end[:2], (g.pose.position.x, g.pose.position.y)), 4),
        'map_minus_odom_yaw_start': None if map_odom_yaw_start is None else round(map_odom_yaw_start, 4),
        'map_minus_odom_yaw_end': None if map_odom_yaw_end is None else round(map_odom_yaw_end, 4),
        'gyro_z_mean': None if gyro_mean is None else round(gyro_mean, 6),
        'samples_data': node.samples,
    }
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in report.items() if k != 'samples_data'},
                     ensure_ascii=False, indent=1))
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
