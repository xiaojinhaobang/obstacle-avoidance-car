#!/usr/bin/env python3
"""Read-only console-session watcher: one JSON line per second plus events."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Watch(Node):
    def __init__(self):
        super().__init__('nav_console_watch')
        self.nav = {}
        self.bridge = {}
        self.pose = None
        self.cmd = (0.0, 0.0)
        self.guard = (0.0, 0.0)
        self.plan_points = 0
        self.plan_count = 0
        self.last_nav_state = None
        self.last_gate = None
        self.last_state = None
        self.last_reason = None
        self.create_subscription(String, '/nav/status', self.on_nav, 10)
        self.create_subscription(String, '/stage0/status', self.on_bridge, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(Twist, '/cmd_vel_imu_commissioning', self.on_guard, 50)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.t0 = time.monotonic()
        self.create_timer(1.0, self.report)

    def on_nav(self, msg):
        try:
            self.nav = json.loads(msg.data)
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

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def on_guard(self, msg):
        self.guard = (msg.linear.x, msg.angular.z)

    def on_plan(self, msg):
        self.plan_count += 1
        self.plan_points = len(msg.poses)

    def gate(self):
        g = self.bridge.get('command_gate') or self.bridge.get('gate') or {}
        return (g.get('state'), g.get('enabled'), g.get('fault'))

    def report(self):
        gate = self.gate()
        nav_state = self.nav.get('nav_state')
        state = self.nav.get('state')
        reason = self.nav.get('zero_reason')
        events = []
        if nav_state != self.last_nav_state:
            events.append('nav_state=%s' % nav_state)
            self.last_nav_state = nav_state
        if gate != self.last_gate:
            events.append('gate=%s' % (gate,))
            self.last_gate = gate
        if state != self.last_state:
            events.append('state=%s' % state)
            self.last_state = state
        if reason != self.last_reason:
            events.append('reason=%s' % reason)
            self.last_reason = reason
        pose = None if self.pose is None else [round(v, 4) for v in self.pose]
        line = {
            't': round(time.monotonic() - self.t0, 1),
            'nav': state,
            'nav_state': nav_state,
            'reason': reason,
            'goal': self.nav.get('goal_xy'),
            'pose': pose,
            'cmd': [round(v, 4) for v in self.cmd],
            'guard': [round(v, 4) for v in self.guard],
            'fwd': self.nav.get('forward_m'),
            'near': self.nav.get('near_m'),
            'plan': [self.plan_count, self.plan_points],
            'gate': gate,
            'fault': self.nav.get('bridge_fault'),
        }
        print(json.dumps(line, ensure_ascii=False), flush=True)
        for e in events:
            print('EVENT ' + e, flush=True)


def main():
    rclpy.init(args=[])
    node = Watch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
