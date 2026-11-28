#!/usr/bin/env python3
"""One bounded real-robot navigation run for the console stack.

Sequence:
  1. /nav/enable true and wait for the bridge command gate to reach IDLE
     (enable_motion accepted + zero handshake done).
  2. Send one /goal_pose (map frame).
  3. Monitor up to --timeout seconds with extra bounds:
       - |y| <= --y-limit, --x-min <= x <= --x-limit in the map frame
       - odometry travel <= --travel-limit
       - abort on bridge fault, safety stop persistence, or terminal nav state
  4. Cancel the goal and /nav/enable false, then write a JSON report.

Usage:
  python3 nav_drive_once.py OUT.json X Y [YAW_DEG] [--timeout 30]
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, String

TERMINAL = {'SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'SEND_FAILED',
            'NO_NAV_SERVER', 'RESULT_None'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DriveOnce(Node):
    def __init__(self, goal, yaw_rad, timeout, x_limit, y_limit, x_min, travel_limit):
        super().__init__('nav_console_drive_once')
        self.goal = goal
        self.yaw_rad = yaw_rad
        self.timeout = timeout
        self.x_limit = x_limit
        self.y_limit = y_limit
        self.x_min = x_min
        self.travel_limit = travel_limit

        self.enable_pub = self.create_publisher(Bool, '/nav/enable', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav/cancel', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

        self.nav_status = {}
        self.bridge = {}
        self.pose = None
        self.pose_count = 0
        self.odom = None
        self.odom_start = None
        self.odom_travel = 0.0
        self.cmd_count = 0
        self.cmd_peak = 0.0
        self.guard_count = 0
        self.guard_peak = 0.0
        self.first_guard_nonzero = None
        self.plan_points = 0
        self.plan_count = 0
        self.start_pose = None
        self.safety_seen = set()
        self.blocked_since = None
        self.events = []

        self.create_subscription(String, '/nav/status', self.on_nav, 10)
        self.create_subscription(String, '/stage0/status', self.on_bridge, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(Twist, '/cmd_vel_imu_commissioning', self.on_guard, 50)
        self.create_subscription(Path, '/plan', self.on_plan, 10)

    def on_nav(self, msg):
        try:
            self.nav_status = json.loads(msg.data)
        except Exception:
            pass

    def on_bridge(self, msg):
        try:
            self.bridge = json.loads(msg.data)
        except Exception:
            pass

    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.pose_count += 1
        if self.start_pose is None:
            self.start_pose = self.pose

    def on_odom(self, msg):
        p = msg.pose.pose
        cur = (p.position.x, p.position.y)
        if self.odom_start is None:
            self.odom_start = cur
        self.odom = cur
        if self.odom_start is not None:
            self.odom_travel = math.dist(self.odom_start, cur)

    def on_cmd(self, msg):
        self.cmd_count += 1
        self.cmd_peak = max(self.cmd_peak, abs(msg.linear.x), abs(msg.angular.z))

    def on_guard(self, msg):
        self.guard_count += 1
        a = max(abs(msg.linear.x), abs(msg.angular.z))
        self.guard_peak = max(self.guard_peak, a)
        if a > 1e-6 and self.first_guard_nonzero is None:
            self.first_guard_nonzero = time.monotonic()

    def on_plan(self, msg):
        self.plan_count += 1
        self.plan_points = len(msg.poses)

    # helpers
    def gate(self):
        g = self.bridge.get('command_gate') or self.bridge.get('gate') or {}
        return g

    def gate_ready(self):
        g = self.gate()
        return (g.get('state') == 'IDLE' and g.get('enabled') is True
                and self.bridge.get('fault') is None)

    def bridge_fault(self):
        return (self.gate().get('fault') or self.bridge.get('fault')
                or self.nav_status.get('bridge_fault'))

    def spin_for(self, seconds, cond=None):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond is not None and cond():
                return True
        return cond() if cond is not None else True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw_deg', type=float, nargs='?', default=0.0)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--x-limit', type=float, default=0.85)
    parser.add_argument('--y-limit', type=float, default=0.30)
    parser.add_argument('--x-min', type=float, default=-0.05)
    parser.add_argument('--travel-limit', type=float, default=0.80)
    args, _ = parser.parse_known_args()

    rclpy.init(args=[])
    node = DriveOnce((args.x, args.y), math.radians(args.yaw_deg), args.timeout,
                     args.x_limit, args.y_limit, args.x_min, args.travel_limit)
    abort_reason = None
    enabled = False
    goal_sent = False
    goal_registered = False
    terminal_state = None

    # Wait for a map pose and bridge status.
    node.spin_for(3.0, lambda: node.pose is not None and node.bridge)
    start_pose = node.pose
    t_enable = time.monotonic()

    # 1) enable
    node.enable_pub.publish(Bool(data=True))
    handshake = node.spin_for(6.0, lambda: node.gate_ready() or node.bridge_fault())
    if not handshake:
        abort_reason = 'handshake_timeout'
    elif node.bridge_fault():
        abort_reason = 'bridge_fault_' + str(node.bridge_fault())
    else:
        enabled = True

    # 2) goal
    if enabled:
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x = args.x
        msg.pose.position.y = args.y
        msg.pose.orientation.z = math.sin(node.yaw_rad / 2)
        msg.pose.orientation.w = math.cos(node.yaw_rad / 2)
        node.goal_pub.publish(msg)
        goal_sent = True
        t_goal = time.monotonic()

        # The manager keeps the last goal's terminal state in /nav/status.
        # Wait until this new goal is registered before trusting terminal states.
        goal_registered = node.spin_for(
            3.0,
            lambda: node.nav_status.get('goal_active') is True
            and node.nav_status.get('nav_state') in ('SENDING', 'ACCEPTED'))
        if not goal_registered:
            abort_reason = 'goal_not_registered'

        # 3) monitor
        while goal_registered and time.monotonic() - t_goal < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            p = node.pose
            if p is not None:
                x, y, _ = p
                if x < args.x_min or x > args.x_limit or abs(y) > args.y_limit:
                    abort_reason = 'corridor_violation'
                    break
            if node.odom_travel > args.travel_limit:
                abort_reason = 'travel_limit'
                break
            if node.bridge_fault():
                abort_reason = 'bridge_fault'
                break
            reasons = node.nav_status.get('zero_reason') or ''
            if reasons:
                node.safety_seen.add(reasons)
            if node.nav_status.get('state') == 'BLOCKED':
                if node.blocked_since is None:
                    node.blocked_since = now
                elif now - node.blocked_since > 6.0:
                    abort_reason = 'safety_blocked'
                    break
            else:
                node.blocked_since = None
            if node.nav_status.get('nav_state') in TERMINAL:
                terminal_state = node.nav_status.get('nav_state')
                break

        # Let the stop settle a moment before disabling.
        node.spin_for(1.0)

    # 4) cancel + disable
    node.cancel_pub.publish(Empty())
    node.enable_pub.publish(Bool(data=False))
    node.spin_for(2.0)

    end_pose = node.pose
    goal_dist = (None if end_pose is None or not goal_sent
                 else math.dist(end_pose[:2], (args.x, args.y)))
    yaw_err = (None if end_pose is None or not goal_sent
               else abs(math.remainder(end_pose[2] - node.yaw_rad, math.tau)))
    nav_state = node.nav_status.get('nav_state')
    report = {
        'goal_xy': [args.x, args.y],
        'yaw_deg': args.yaw_deg,
        'timeout_s': args.timeout,
        'start_map_pose': None if start_pose is None else [round(v, 4) for v in start_pose],
        'end_map_pose': None if end_pose is None else [round(v, 4) for v in end_pose],
        'goal_distance_m': None if goal_dist is None else round(goal_dist, 4),
        'goal_yaw_error_rad': None if yaw_err is None else round(yaw_err, 4),
        'odom_travel_m': round(node.odom_travel, 4),
        'plan_count': node.plan_count,
        'plan_points': node.plan_points,
        'cmd_count': node.cmd_count,
        'cmd_peak_abs': round(node.cmd_peak, 4),
        'guard_count': node.guard_count,
        'guard_peak_abs': round(node.guard_peak, 4),
        'guard_first_nonzero_s_after_enable': None if node.first_guard_nonzero is None
        else round(node.first_guard_nonzero - t_enable, 3),
        'nav_state': nav_state,
        'terminal_state': terminal_state,
        'goal_registered': goal_registered,
        'zero_reasons_seen': sorted(x for x in node.safety_seen if x),
        'bridge_fault': node.bridge_fault(),
        'gate_state_end': node.gate().get('state'),
        'abort_reason': abort_reason,
        'checks': {
            'enabled_handshake': enabled,
            'goal_sent': goal_sent,
            'goal_registered': goal_registered,
            'robot_moved': node.odom_travel > 0.05,
            'arrived_within_0_10m': goal_dist is not None and goal_dist <= 0.10,
            'nav_succeeded': terminal_state == 'SUCCEEDED',
            'no_bridge_fault': node.bridge_fault() is None,
            'no_corridor_or_travel_abort': abort_reason not in
            ('corridor_violation', 'travel_limit'),
        },
        'passed': (enabled and goal_sent and goal_registered
                   and node.odom_travel > 0.05
                   and goal_dist is not None and goal_dist <= 0.10
                   and terminal_state == 'SUCCEEDED' and node.bridge_fault() is None),
    }
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=2)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
