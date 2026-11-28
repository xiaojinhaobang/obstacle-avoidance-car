#!/usr/bin/env python3
"""Pure chassis straight test: no map, no planner.

Enable the guard, publish /cmd_vel (vx, 0) at 30 Hz for N seconds, then stop
and disable. The nav_manager still enforces the lidar safety gate.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ChassisTest(Node):
    def __init__(self):
        super().__init__('chassis_straight_test')
        self.amcl = None
        self.odom = None
        self.gyro = 0.0
        self.nav = {}
        self.bridge = {}
        self.guard = (0.0, 0.0)
        self.samples = []
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Twist, '/cmd_vel_imu_commissioning', self.on_guard, 50)
        self.create_subscription(String, '/nav/status', self.on_nav, 10)
        self.create_subscription(String, '/stage0/status', self.on_bridge, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.enable_pub = self.create_publisher(Bool, '/nav/enable', 10)

    def on_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_odom(self, m):
        p = m.pose.pose
        t = m.twist.twist
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation), t.linear.x, t.angular.z)

    def on_imu(self, m):
        self.gyro = m.angular_velocity.z

    def on_guard(self, m):
        self.guard = (m.linear.x, m.angular.z)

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

    def gate_ready(self):
        g = self.bridge.get('command_gate') or {}
        return g.get('state') == 'IDLE' and g.get('enabled') is True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--speed', type=float, default=0.25)
    ap.add_argument('--seconds', type=float, default=3.0)
    args, _ = ap.parse_known_args()
    rclpy.init(args=[])
    n = ChassisTest()

    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        rclpy.spin_once(n, timeout_sec=0.05)
    start_odom = n.odom
    start_amcl = n.amcl
    n.enable_pub.publish(Bool(data=True))
    t1 = time.monotonic()
    armed = False
    while time.monotonic() - t1 < 8.0:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.gate_ready() and n.nav.get('state') == 'ARMED':
            armed = True
            break
    t2 = time.monotonic()
    cmd = Twist()
    cmd.linear.x = args.speed
    gyro_sum = 0.0
    gyro_n = 0
    while time.monotonic() - t2 < args.seconds:

        n.cmd_pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.01)
        if n.odom is not None:
            n.samples.append({
                't': round(time.monotonic() - t2, 3),
                'amcl': None if n.amcl is None else [round(v, 4) for v in n.amcl],
                'odom': [round(v, 4) for v in n.odom],
                'guard': [round(v, 4) for v in n.guard],
                'gyro_z': round(n.gyro, 5),
            })
            gyro_sum += n.gyro
            gyro_n += 1
    # stop
    stop = Twist()
    t3 = time.monotonic()
    while time.monotonic() - t3 < 1.2:
        n.cmd_pub.publish(stop)
        rclpy.spin_once(n, timeout_sec=0.02)
    n.enable_pub.publish(Bool(data=False))
    t4 = time.monotonic()
    while time.monotonic() - t4 < 1.0:
        rclpy.spin_once(n, timeout_sec=0.05)

    sx, sy, syaw = start_odom[:3] if start_odom else (0, 0, 0)
    max_lat = 0.0
    max_guard = 0.0
    for s in n.samples:
        dx = s['odom'][0] - sx
        dy = s['odom'][1] - sy
        max_lat = max(max_lat, abs(-math.sin(syaw) * dx + math.cos(syaw) * dy))
        max_guard = max(max_guard, abs(s['guard'][0]), abs(s['guard'][1]))
    end_odom = n.odom
    report = {
        'armed': armed,
        'speed_cmd': args.speed,
        'seconds': args.seconds,
        'start_odom': None if start_odom is None else [round(v, 4) for v in start_odom],
        'end_odom': None if end_odom is None else [round(v, 4) for v in end_odom],
        'travel_m': 0.0 if start_odom is None or end_odom is None else round(
            math.dist(start_odom[:2], end_odom[:2]), 4),
        'yaw_change_rad': 0.0 if start_odom is None or end_odom is None else round(
            math.remainder(end_odom[2] - start_odom[2], math.tau), 4),
        'max_lateral_m': round(max_lat, 4),
        'gyro_z_mean': None if gyro_n == 0 else round(gyro_sum / gyro_n, 5),
        'guard_peak': round(max_guard, 4),
        'start_amcl': start_amcl,
        'end_amcl': n.amcl,
        'samples': n.samples,
    }
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in report.items() if k != 'samples'}, ensure_ascii=False, indent=1))
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
