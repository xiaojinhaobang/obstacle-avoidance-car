#!/usr/bin/env python3
"""Console navigation manager.

Responsibilities:
  * sole publisher of the base-bridge command topic (/cmd_vel_imu_commissioning);
  * forward Nav2 controller/behavior velocities only while armed and safe;
  * immediate zero + latch on emergency stop, lidar proximity, stale inputs,
    bridge fault, or bridge disable;
  * bridge /goal_pose to the Nav2 NavigateToPose action and cancel it on demand;
  * toggle the bridge `enable_motion` parameter (runtime-mutable, read-only
    bridge refuses to enable unless its own readiness checks pass);
  * publish /nav/status JSON for the web console.

Inputs (topics):
  /goal_pose            geometry_msgs/PoseStamped   (console click)
  /cmd_vel              geometry_msgs/Twist          (Nav2 controller)
  /scan                 sensor_msgs/LaserScan        (safety + coverage)
  /odometry/filtered    nav_msgs/Odometry            (freshness)
  /stage0/status        std_msgs/String (JSON)       (bridge gate state)
  /nav/enable           std_msgs/Bool
  /nav/cancel           std_msgs/Empty
  /nav/estop            std_msgs/Empty

Output:
  /cmd_vel_imu_commissioning  geometry_msgs/Twist (20 Hz, zeros when not armed)
  /nav/status                 std_msgs/String (JSON, 2 Hz)
"""
import json
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String


class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')
        self._lock = threading.RLock()

        def p(name, default):
            self.declare_parameter(name, default)
            return self.get_parameter(name).value

        self.p_cmd_out = p('cmd_out_topic', '/cmd_vel_imu_commissioning')
        self.p_cmd_in = p('cmd_in_topic', '/cmd_vel')
        self.p_scan = p('scan_topic', '/scan')
        self.p_odom = p('odom_topic', '/odometry/filtered')
        self.p_goal = p('goal_topic', '/goal_pose')
        self.p_status = p('status_topic', '/nav/status')
        self.p_enable = p('enable_topic', '/nav/enable')
        self.p_cancel = p('cancel_topic', '/nav/cancel')
        self.p_estop = p('estop_topic', '/nav/estop')
        self.p_bridge_node = p('bridge_node', '/stage0_duplex_base_bridge')
        self.p_bridge_param = p('bridge_enable_param', 'enable_motion')
        send_hz = float(p('send_hz', 20.0))
        self.p_scan_to = float(p('scan_timeout_s', 0.5))
        self.p_odom_to = float(p('odom_timeout_s', 0.5))
        self.p_cmd_to = float(p('cmd_timeout_s', 0.3))
        # Forward corridor must cover the body, not twice its width: at 0.18 m
        # a parallel side wall is misread as an obstacle ahead.
        self.p_fwd_half = float(p('forward_half_width_m', 0.10))
        self.p_fwd_stop = float(p('forward_stop_m', 0.20))
        self.p_fwd_min_x = float(p('forward_min_x_m', 0.03))
        self.p_near_stop = float(p('near_stop_m', 0.15))  # legacy radial guard
        # Rectangle clearance guard: distance from each scan point to the body
        # rectangle. A wall 15 cm to the side is ~8 cm from the body and must
        # not stop the robot; a corner 6 cm away must.
        self.p_body_hl = float(p('body_half_length_m', 0.1125))
        self.p_body_hw = float(p('body_half_width_m', 0.0715))
        self.p_body_clearance = float(p('body_clearance_m', 0.06))
        self.p_min_valid = int(p('min_valid_points', 30))
        self.p_max_lin = float(p('max_linear_mps', 0.12))
        self.p_max_ang = float(p('max_angular_radps', 0.35))
        # Fixed laser_link -> base_link mount (matches stage2 robot_state_publisher).
        # Avoids a full Python TF listener, which cost ~30% CPU on the board.
        self.p_laser_x = float(p('laser_offset_x_m', 0.035))
        self.p_laser_y = float(p('laser_offset_y_m', 0.0))
        self.p_laser_yaw = float(p('laser_offset_yaw_rad', 0.0))
        # Bounded reverse recovery when a dynamic obstacle gets too close.
        self.p_rev_enabled = bool(p('reverse_enabled', True))
        self.p_rev_trigger = float(p('reverse_trigger_m', 0.22))
        self.p_rev_clear = float(p('reverse_clear_m', 0.35))
        self.p_rev_speed = float(p('reverse_speed_mps', 0.04))
        self.p_rev_max_m = float(p('reverse_max_m', 0.40))
        self.p_rev_max_s = float(p('reverse_max_s', 8.0))
        self.p_rear_min = float(p('rear_min_m', 0.22))
        self.p_rear_stop = float(p('rear_stop_m', 0.15))
        self.p_rev_max_count = int(p('reverse_max_count', 2))
        self.p_rev_total_max = float(p('reverse_total_max_m', 0.6))
        self.p_rear_half_angle = math.radians(float(p('rear_half_angle_deg', 60.0)))
        self.p_rev_min_gain = float(p('reverse_min_gain_m', 0.10))
        self.p_stall_enabled = bool(p('reverse_stall_enabled', True))
        self.p_stall_s = float(p('reverse_stall_s', 2.5))
        self.p_stall_fwd = float(p('reverse_stall_fwd_m', 0.45))
        # How long the controller may stay silent (RPP collision stop) before
        # nav_manager backs away. Shorter = quicker detour, but must tolerate
        # normal replan gaps (controller runs at 15 Hz).
        self.p_silent_s = float(p('controller_silent_reverse_s', 0.8))
        # Steering while reversing: turn the heading toward the side with more
        # front clearance so the next forward attempt can go around the
        # obstacle instead of repeating the same straight-line ping-pong.
        self.p_rev_steer_enabled = bool(p('reverse_steer_enabled', True))
        self.p_rev_steer = float(p('reverse_steer_radps', 0.20))
        self.p_rev_steer_margin = float(p('reverse_steer_margin_m', 0.10))
        # Separate from the left/right asymmetry margin: the clearance at which
        # steering is considered impossible. Reversing happens in tight spots,
        # so this must be small (body clearance, not radial distance).
        self.p_rev_steer_min_clearance = float(p('reverse_steer_min_clearance_m', 0.03))
        self.p_rev_near_min = float(p('reverse_near_min_m', 0.12))
        # Goal capture / overshoot recovery in the map frame (from /amcl_pose).
        # RPP with a fixed 0.30 m lookahead overshoots the final pose and then
        # circles; brake near the goal, declare arrival inside the capture
        # radius, and back straight up when the robot has passed the goal.
        self.p_goal_pose_topic = p('goal_pose_topic', '/amcl_pose')
        self.p_goal_pose_to = float(p('goal_pose_timeout_s', 1.0))
        self.p_goal_capture = float(p('goal_capture_m', 0.12))
        self.p_goal_brake_dist = float(p('goal_brake_dist_m', 0.45))
        self.p_goal_brake_gain = float(p('goal_brake_gain', 0.5))
        self.p_goal_brake_min = float(p('goal_brake_min_mps', 0.05))
        self.p_goal_overshoot_arm = float(p('goal_overshoot_arm_m', 0.60))
        self.p_goal_overshoot_delta = float(p('goal_overshoot_delta_m', 0.12))
        self.p_goal_backup_enabled = bool(p('goal_backup_enabled', True))
        self.p_goal_backup_speed = float(p('goal_backup_speed_mps', 0.05))
        self.p_goal_backup_max_m = float(p('goal_backup_max_m', 0.40))
        self.p_goal_backup_max_s = float(p('goal_backup_max_s', 5.0))

        # Shared state (guarded by self._lock).
        self.armed = False
        self.estop = False
        self.bridge_fault = None
        self.zero_reason = 'disarmed'
        self.last_cmd = (0.0, 0.0)
        self.last_cmd_mono = None
        self.odom_xy = None
        self.reverse_state = 'idle'
        self.reverse_start_xy = None
        self.reverse_start_mono = None
        self.reverse_start_fwd = None
        self.reverse_count = 0
        self.reverse_total_m = 0.0
        self.reverse_omega = 0.0
        self.map_pose = None
        self.map_pose_mono = None
        self.goal_dmin = math.inf
        self.goal_backup_state = None
        self.reenable_pending = False
        self.goal_moved_m = 0.0
        self.last_motion_xy = None
        self.last_motion_mono = time.monotonic()
        self.scan = None
        self.scan_mono = None
        self.odom_mono = None
        self.laser_xy = None
        self.goal_active = False
        self.goal_xy = None
        self.nav_state = 'IDLE'
        self.goal_handle = None
        self.goal_seq = 0
        self.feedback = {}
        self.blocked_since = None
        self.last_blocked = False
        self.hold_until = 0.0
        self.status_text = ''
        self.pending_param_since = None
        self._trig_key = None
        self._cos = None
        self._sin = None
        self._eval_cache = None
        self._eval_period = float(p('eval_period_s', 0.2))

        # Callback groups: main state in one serialized group; the parameter
        # client needs its own reentrant group so its response can complete
        # while the enable callback is still running under the executor.
        main_group = MutuallyExclusiveCallbackGroup()
        self._param_group = ReentrantCallbackGroup()

        self.cmd_pub = self.create_publisher(Twist, self.p_cmd_out, 10)
        self.status_pub = self.create_publisher(String, self.p_status, 10)

        self.create_subscription(Twist, self.p_cmd_in, self.on_cmd, 10, callback_group=main_group)
        self.create_subscription(LaserScan, self.p_scan, self.on_scan,
                                 qos_profile_sensor_data, callback_group=main_group)
        self.create_subscription(Odometry, self.p_odom, self.on_odom, 10, callback_group=main_group)
        self.create_subscription(PoseStamped, self.p_goal, self.on_goal, 10, callback_group=main_group)
        self.create_subscription(PoseWithCovarianceStamped, self.p_goal_pose_topic,
                                 self.on_goal_pose, 10, callback_group=main_group)
        self.create_subscription(String, '/stage0/status', self.on_bridge_status, 10,
                                 callback_group=main_group)
        self.create_subscription(Bool, self.p_enable, self.on_enable, 10, callback_group=main_group)
        self.create_subscription(Empty, self.p_cancel, self.on_cancel_msg, 10, callback_group=main_group)
        self.create_subscription(Empty, self.p_estop, self.on_estop_msg, 10, callback_group=main_group)

        self.param_client = self.create_client(
            SetParameters, self.p_bridge_node + '/set_parameters',
            callback_group=self._param_group)
        try:
            self.param_client.wait_for_service(timeout_sec=5.0)
        except Exception:
            pass
        self.pending_param_value = None

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                       callback_group=main_group)

        self.timer = self.create_timer(1.0 / send_hz, self.tick, callback_group=main_group)
        self.status_timer = self.create_timer(0.5, self.publish_status, callback_group=main_group)
        self.get_logger().info(
            'nav_manager up: out=%s fwd_stop=%.2f near_stop=%.2f '
            'reverse=%s trig=%.2f clear=%.2f max=%.2f steer=%s/%.2f armed=false' %
            (self.p_cmd_out, self.p_fwd_stop, self.p_near_stop,
             self.p_rev_enabled, self.p_rev_trigger, self.p_rev_clear,
             self.p_rev_max_m, self.p_rev_steer_enabled, self.p_rev_steer))

    # ---------------------------------------------------------------- inputs
    def on_cmd(self, msg):
        with self._lock:
            self.last_cmd = (msg.linear.x, msg.angular.z)
            self.last_cmd_mono = time.monotonic()

    def on_scan(self, msg):
        with self._lock:
            self.scan = msg
            self.scan_mono = time.monotonic()

    def on_odom(self, msg):
        with self._lock:
            self.odom_mono = time.monotonic()
            pos = msg.pose.pose.position
            new_xy = (pos.x, pos.y)
            if self.odom_xy is not None:
                step = math.dist(new_xy, self.odom_xy)
                if step > 0.005:
                    self.goal_moved_m += step
            self.odom_xy = new_xy
            if (self.last_motion_xy is None
                    or math.dist(self.odom_xy, self.last_motion_xy) > 0.005):
                self.last_motion_xy = self.odom_xy
                self.last_motion_mono = self.odom_mono

    def on_goal_pose(self, msg):
        with self._lock:
            p = msg.pose.pose.position
            self.map_pose = (p.x, p.y)
            self.map_pose_mono = time.monotonic()

    def on_bridge_status(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        gate = d.get('command_gate') or d.get('gate') or {}
        fault = gate.get('fault') or d.get('fault')
        with self._lock:
            if fault and fault != self.bridge_fault:
                self.bridge_fault = fault
                self.armed = False
                self.zero_reason = 'bridge_fault:' + str(fault)
                self.get_logger().error('bridge fault latched: %s' % fault)
                self._cancel_goal_locked('bridge fault')
            elif not fault:
                self.bridge_fault = None
                if self.reenable_pending:
                    self.reenable_pending = False
                    self._try_enable()

    # ---------------------------------------------------------------- safety
    def _laser_offset(self, _now_mono):
        if self.laser_xy is None:
            self.laser_xy = (self.p_laser_x, self.p_laser_y, self.p_laser_yaw)
        return self.laser_xy

    def _evaluate(self):
        """Return (reasons, metrics) without mutating state."""
        now = time.monotonic()
        reasons = []
        fwd = math.inf
        near = math.inf
        rear = math.inf
        left = math.inf
        right = math.inf
        clearance = math.inf
        valid = 0
        scan = self.scan
        if scan is None or self.scan_mono is None or now - self.scan_mono > self.p_scan_to:
            reasons.append('scan_stale')
        if self.odom_mono is None or now - self.odom_mono > self.p_odom_to:
            reasons.append('odom_stale')
        if scan is not None and 'scan_stale' not in reasons:
            off = self._laser_offset(now)
            if off is None:
                reasons.append('laser_tf')
                off = (0.0, 0.0, 0.0)
            ox, oy, yaw = off
            cy, sy = math.cos(yaw), math.sin(yaw)
            rmax = scan.range_max if math.isfinite(scan.range_max) else 8.0
            key = (len(scan.ranges), scan.angle_min, scan.angle_increment)
            if key != self._trig_key:
                n = len(scan.ranges)
                self._cos = [math.cos(scan.angle_min + i * scan.angle_increment)
                             for i in range(n)]
                self._sin = [math.sin(scan.angle_min + i * scan.angle_increment)
                             for i in range(n)]
                self._trig_key = key
            cos_l, sin_l = self._cos, self._sin
            for i, r in enumerate(scan.ranges):
                if not math.isfinite(r) or r < scan.range_min or r > rmax or r <= 0.055:
                    continue
                lx = r * cos_l[i]
                ly = r * sin_l[i]
                x = ox + cy * lx - sy * ly
                y = oy + sy * lx + cy * ly
                valid += 1
                d = math.hypot(x, y)
                if d < near:
                    near = d
                dx = abs(x) - self.p_body_hl
                dy = abs(y) - self.p_body_hw
                rect = math.hypot(dx if dx > 0 else 0.0, dy if dy > 0 else 0.0)
                if rect < clearance:
                    clearance = rect
                if abs(math.atan2(y, x)) > math.pi - self.p_rear_half_angle and d < rear:
                    rear = d
                if abs(y) <= self.p_fwd_half and self.p_fwd_min_x <= x and x < fwd:
                    fwd = x
                # Front half-plane split by side, used to pick the reverse
                # steering direction (left is +y in base_link).
                if x > 0.02:
                    if y >= 0.05 and d < left:
                        left = d
                    elif y <= -0.05 and d < right:
                        right = d
            if valid < self.p_min_valid:
                reasons.append('scan_coverage')
            if fwd < self.p_fwd_stop:
                reasons.append('forward_obstacle')
            if clearance < self.p_body_clearance:
                reasons.append('near_obstacle')
        metrics = {'forward_m': None if math.isinf(fwd) else round(fwd, 4),
                   'near_m': None if math.isinf(near) else round(near, 4),
                   'rear_m': None if math.isinf(rear) else round(rear, 4),
                   'left_m': None if math.isinf(left) else round(left, 4),
                   'right_m': None if math.isinf(right) else round(right, 4),
                   'clearance_m': None if math.isinf(clearance) else round(clearance, 4),
                   'valid_points': valid}
        return reasons, metrics

    # ---------------------------------------------------------------- control
    def _zero(self, reason):
        self.zero_reason = reason
        out = Twist()
        self.cmd_pub.publish(out)

    def tick(self):
        with self._lock:
            now = time.monotonic()
            cache = self._eval_cache
            if cache is None or now - cache[2] >= self._eval_period:
                reasons, metrics = self._evaluate()
                self._eval_cache = (reasons, metrics, now)
            else:
                reasons, metrics = cache[0], cache[1]
            self._metrics = metrics

            blocked = bool(reasons)
            self.last_blocked = blocked
            if blocked:
                if self.blocked_since is None:
                    self.blocked_since = now
                    self.get_logger().warn('safety stop: ' + ','.join(reasons))
            else:
                if self.blocked_since is not None:
                    self.get_logger().info('safety clear')
                self.blocked_since = None

            if self.estop:
                self._end_reverse('estop')
                self._end_goal_backup()
                self._zero('estop')
                return
            if not self.armed:
                self._end_reverse('disarmed')
                self._end_goal_backup()
                self._zero('disarmed')
                return
            if self.bridge_fault:
                self._end_reverse('bridge_fault')
                self._end_goal_backup()
                self._zero('bridge_fault')
                return
            if now < self.hold_until:
                # Let the bridge's zero handshake complete before any motion.
                self._end_reverse('handshake_hold')
                self._zero('handshake_hold')
                return
            if 'scan_stale' in reasons or 'odom_stale' in reasons:
                self._end_reverse('stale')
                self._end_goal_backup()
                self._zero(','.join(reasons))
                return
            # Goal capture: inside the capture radius we call it arrived, so a
            # missed Nav2 goal checker cannot trigger another loop.
            d_goal = self._goal_distance(now)
            if d_goal is not None and self.goal_active:
                self.goal_dmin = min(self.goal_dmin, d_goal)
                if d_goal <= self.p_goal_capture:
                    self._end_goal_backup()
                    self._cancel_goal_locked('goal captured')
                    self._zero('goal_captured')
                    return
            if self.goal_backup_state is not None:
                self._goal_backup_step(now, d_goal)
                return
            fwd = metrics.get('forward_m')
            rear = metrics.get('rear_m')
            clearance = metrics.get('clearance_m')
            if self.reverse_state == 'reversing':
                self._reverse_step(now, fwd, rear, clearance)
                return
            if blocked:
                if self._can_reverse(fwd, rear):
                    self._start_reverse(now)
                    self._publish_reverse()
                    return
                self._zero(','.join(reasons))
                return
            # Nav2 sometimes stops earlier than the 0.20 m guard (inflation /
            # collision check). If the robot is stalled with an obstacle ahead
            # and a clear rear, back away to reopen planning space.
            if (self.p_stall_enabled and self.goal_active
                    and self.goal_moved_m > 0.10
                    and now - self.last_motion_mono > self.p_stall_s
                    and self.feedback.get('distance_remaining', 999.0) > 0.25
                    and fwd is not None and fwd < self.p_stall_fwd
                    and self._can_reverse(fwd, rear, trigger=self.p_stall_fwd)):
                self._start_reverse(now)
                self._publish_reverse()
                return
            # Overshoot: the robot has passed the goal and is moving away.
            # Back straight up instead of letting the planner loop around.
            if (d_goal is not None and self.goal_active and self.p_goal_backup_enabled
                    and self.goal_dmin <= self.p_goal_overshoot_arm
                    and d_goal > self.goal_dmin + self.p_goal_overshoot_delta):
                self._start_goal_backup(now, d_goal)
                self._goal_backup_step(now, d_goal)
                return
            # Controller went silent with a tight front: RPP can stop without
            # tripping our own gate (it used to fault on the inflated costmap),
            # which left the car standing still. Back away instead.
            if (self.p_stall_enabled and self.goal_active
                    and self.last_cmd_mono is not None
                    and now - self.last_cmd_mono > self.p_silent_s
                    and fwd is not None and fwd < 0.30
                    and self._can_reverse(fwd, rear, trigger=0.30)):
                self._start_reverse(now)
                self._publish_reverse()
                return
            if self.last_cmd_mono is None or now - self.last_cmd_mono > self.p_cmd_to:
                self._zero('no_cmd')
                return
            vx = max(0.0, min(self.p_max_lin, float(self.last_cmd[0])))
            wz = max(-self.p_max_ang, min(self.p_max_ang, float(self.last_cmd[1])))
            if d_goal is not None and 0 < d_goal < self.p_goal_brake_dist:
                vx = min(vx, max(self.p_goal_brake_min,
                                 self.p_goal_brake_gain * d_goal))
            out = Twist()
            out.linear.x = vx
            out.angular.z = wz
            self.zero_reason = 'active'
            self.cmd_pub.publish(out)

    # ---------------------------------------------------------------- reverse
    def _can_reverse(self, fwd, rear, trigger=None):
        trig = self.p_rev_trigger if trigger is None else trigger
        if not self.p_rev_enabled or not self.goal_active:
            return False
        if self.nav_state in ('SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'SEND_FAILED'):
            return False
        if fwd is None or fwd >= trig:
            return False
        if rear is not None and rear < self.p_rear_min:
            return False
        # A count/total of 0 (or negative) means unlimited reverses within one
        # goal. Each individual reverse is still bounded by reverse_max_m /
        # reverse_max_s and the rear-clearance gates above.
        if self.p_rev_max_count > 0 and self.reverse_count >= self.p_rev_max_count:
            return False
        if (self.p_rev_total_max > 0
                and self.reverse_total_m >= self.p_rev_total_max):
            return False
        return True

    def _choose_reverse_steer(self):
        """Turn the heading toward the side with more front clearance."""
        if not self.p_rev_steer_enabled:
            return 0.0
        m = self._metrics
        near = m.get('clearance_m')
        if near is not None and near < self.p_rev_steer_min_clearance:
            return 0.0
        left, right = m.get('left_m'), m.get('right_m')
        if left is None and right is None:
            return 0.0
        if left is None:
            return -self.p_rev_steer
        if right is None:
            return self.p_rev_steer
        if left - right >= self.p_rev_steer_margin:
            return self.p_rev_steer
        if right - left >= self.p_rev_steer_margin:
            return -self.p_rev_steer
        return 0.0

    def _start_reverse(self, now):
        self.reverse_state = 'reversing'
        self.reverse_start_xy = self.odom_xy
        self.reverse_start_mono = now
        self.reverse_start_fwd = self._metrics.get('forward_m')
        self.reverse_omega = self._choose_reverse_steer()
        self.reverse_count += 1
        self.get_logger().warn(
            'reverse recovery #%d: forward=%s rear=%s left=%s right=%s clearance=%s steer=%.2f' %
            (self.reverse_count, self._metrics.get('forward_m'),
             self._metrics.get('rear_m'), self._metrics.get('left_m'),
             self._metrics.get('right_m'), self._metrics.get('clearance_m'),
             self.reverse_omega))

    def _publish_reverse(self):
        out = Twist()
        out.linear.x = -abs(self.p_rev_speed)
        out.angular.z = self.reverse_omega
        self.zero_reason = 'reversing'
        self.cmd_pub.publish(out)

    def _reverse_step(self, now, fwd, rear, near=None):
        dist = 0.0
        if self.reverse_start_xy is not None and self.odom_xy is not None:
            dist = math.dist(self.reverse_start_xy, self.odom_xy)
        target = self.p_rev_clear
        if self.reverse_start_fwd is not None:
            target = max(target, self.reverse_start_fwd + self.p_rev_min_gain)
        reason = None
        if fwd is not None and fwd >= target:
            reason = 'clear'
        elif dist >= self.p_rev_max_m:
            reason = 'max_distance'
        elif (self.reverse_start_mono is not None
              and now - self.reverse_start_mono >= self.p_rev_max_s):
            reason = 'max_time'
        elif rear is not None and rear < self.p_rear_stop:
            reason = 'rear_close'
        elif near is not None and near < self.p_rev_near_min:
            reason = 'near_close'
        elif not self.goal_active:
            reason = 'no_goal'
        if reason is None:
            self._publish_reverse()
            return
        self._end_reverse(reason)
        self._zero('reverse_' + reason)

    def _end_reverse(self, reason):
        if self.reverse_state != 'reversing':
            self.reverse_state = 'idle'
            return
        dist = 0.0
        if self.reverse_start_xy is not None and self.odom_xy is not None:
            dist = math.dist(self.reverse_start_xy, self.odom_xy)
        self.reverse_total_m += dist
        self.reverse_state = 'idle'
        self.reverse_omega = 0.0
        self.reverse_start_xy = None
        self.reverse_start_mono = None
        self.reverse_start_fwd = None
        self.get_logger().info(
            'reverse done (%s): %.3f m, total %.3f m' % (reason, dist, self.reverse_total_m))

    # ------------------------------------------------------------ goal capture
    def _goal_distance(self, now):
        if self.goal_xy is None or self.map_pose is None or self.map_pose_mono is None:
            return None
        if now - self.map_pose_mono > self.p_goal_pose_to:
            return None
        return math.hypot(self.map_pose[0] - self.goal_xy[0],
                          self.map_pose[1] - self.goal_xy[1])

    def _start_goal_backup(self, now, d):
        self.goal_backup_state = {'start_xy': self.odom_xy, 'start_mono': now}
        self.get_logger().warn(
            'goal overshoot: d=%.2f m, best=%.2f m; backing up instead of looping'
            % (d, self.goal_dmin))

    def _goal_backup_step(self, now, d):
        st = self.goal_backup_state
        if st is None:
            return
        dist = 0.0
        if st['start_xy'] is not None and self.odom_xy is not None:
            dist = math.dist(self.odom_xy, st['start_xy'])
        rear = self._metrics.get('rear_m')
        reason = None
        if d is not None and d <= self.p_goal_capture:
            reason = 'captured'
        elif not self.goal_active:
            reason = 'no_goal'
        elif rear is not None and rear < self.p_rear_min:
            reason = 'rear_close'
        elif dist >= self.p_goal_backup_max_m:
            reason = 'max_distance'
        elif now - st['start_mono'] >= self.p_goal_backup_max_s:
            reason = 'max_time'
        if reason is None:
            out = Twist()
            out.linear.x = -abs(self.p_goal_backup_speed)
            self.zero_reason = 'goal_backup'
            self.cmd_pub.publish(out)
            return
        self._end_goal_backup()
        if reason in ('captured', 'max_distance', 'max_time'):
            # End the goal here: letting Nav2 replan from here is exactly the
            # loop-around behaviour we are replacing.
            self._cancel_goal_locked('goal backup ' + reason)
            self._zero('goal_backup_' + reason)
        else:
            self._zero('goal_backup_' + reason)

    def _end_goal_backup(self):
        if self.goal_backup_state is not None:
            self.get_logger().info('goal backup ended')
        self.goal_backup_state = None

    # ---------------------------------------------------------------- bridge
    def _request_bridge_enable(self, value):
        with self._lock:
            self.pending_param_value = value
            self.pending_param_since = time.monotonic()
        if not self.param_client.service_is_ready():
            self.get_logger().error('bridge set_parameters service not available')
            with self._lock:
                self.pending_param_value = None
                self.pending_param_since = None
                self.armed = False
                self.zero_reason = 'bridge_service_unavailable'
            return
        request = SetParameters.Request()
        request.parameters = [
            Parameter(self.p_bridge_param, Parameter.Type.BOOL, bool(value)).to_parameter_msg()]
        try:
            future = self.param_client.call_async(request)
        except Exception as exc:  # service discovery / client errors
            self.get_logger().error('bridge parameter request failed: %s' % exc)
            with self._lock:
                self.pending_param_value = None
                self.pending_param_since = None
                self.armed = False
                self.zero_reason = 'enable_request_failed'
            return
        future.add_done_callback(self._bridge_param_done)

    def _bridge_param_done(self, future):
        value = self.pending_param_value
        ok, detail = False, ''
        try:
            results = future.result().results
            ok = all(r.successful for r in results)
            detail = '; '.join(r.reason for r in results if r.reason)
        except Exception as exc:
            detail = str(exc)
        with self._lock:
            self.pending_param_value = None
            self.pending_param_since = None
            if value:
                if not ok:
                    self.armed = False
                    self.zero_reason = 'enable_rejected'
                    self.get_logger().error('bridge enable rejected: %s' % detail)
                else:
                    self.zero_reason = 'waiting_for_goal'
                    self.get_logger().info('bridge enabled')
            else:
                # Always force disarmed when disabling, regardless of result.
                self.armed = False
                self.zero_reason = 'disabled'
                if ok:
                    self.get_logger().info('bridge disabled')
                else:
                    self.get_logger().warn('bridge disable returned failure: %s' % detail)

    # ---------------------------------------------------------------- actions
    def on_goal(self, msg):
        with self._lock:
            if self.nav_client is None:
                return
            if not self.nav_client.server_is_ready():
                self.nav_state = 'NO_NAV_SERVER'
                self.get_logger().warn('navigate_to_pose action server not ready')
                return
            if self.goal_handle is not None:
                self._cancel_goal_locked('new goal')
            goal = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = msg.header.frame_id or 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose = msg.pose
            goal.pose = pose
            self.goal_xy = (msg.pose.position.x, msg.pose.position.y)
            self.goal_active = True
            self.nav_state = 'SENDING'
            self.feedback = {}
            self.reverse_count = 0
            self.reverse_total_m = 0.0
            self.reverse_state = 'idle'
            self.reverse_omega = 0.0
            self.reverse_start_xy = None
            self.reverse_start_mono = None
            self.reverse_start_fwd = None
            self.goal_moved_m = 0.0
            self.last_motion_mono = time.monotonic()
            self.goal_dmin = math.inf
            self.goal_backup_state = None
            self.goal_seq += 1
            seq = self.goal_seq
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._on_feedback)
        send_future.add_done_callback(lambda f: self._on_goal_response(f, seq))

    def _on_goal_response(self, future, seq):
        if seq != self.goal_seq:
            return
        try:
            handle = future.result()
        except Exception as exc:
            with self._lock:
                self.nav_state = 'SEND_FAILED'
                self.goal_active = False
            self.get_logger().error('goal send failed: %s' % exc)
            return
        if handle is None or not handle.accepted:
            with self._lock:
                self.nav_state = 'REJECTED'
                self.goal_active = False
            self.get_logger().warn('goal rejected')
            return
        with self._lock:
            self.goal_handle = handle
            self.nav_state = 'ACCEPTED'
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_goal_result(f, seq))
        self.get_logger().info('goal accepted: %.2f, %.2f' % self.goal_xy)

    def _on_feedback(self, msg):
        fb = msg.feedback
        with self._lock:
            self.feedback = {'distance_remaining': round(float(fb.distance_remaining), 3),
                             'navigation_time_s': round(float(fb.navigation_time.sec), 2)}

    def _on_goal_result(self, future, seq):
        if seq != self.goal_seq:
            # Result of a canceled/preempted older goal; do not clear the
            # active goal's state or the reverse-recovery trigger.
            return
        try:
            status = future.result().status
        except Exception:
            status = None
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}
        with self._lock:
            self.nav_state = names.get(status, 'RESULT_%s' % status)
            self.goal_active = False
            self.goal_handle = None
            self._zero('goal_' + self.nav_state.lower())
        self.get_logger().info('goal result: %s' % self.nav_state)

    def _cancel_goal_locked(self, why):
        handle = self.goal_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self.goal_handle = None
        self.goal_active = False
        self.nav_state = 'CANCELED'
        self.get_logger().info('goal cancel: %s' % why)

    # ---------------------------------------------------------------- messages
    def _try_enable(self):
        if self.bridge_fault:
            # Transient gate faults (e.g. COMMAND_EXPIRED_OR_SOURCE_LOST after
            # a host scheduling stall) latch until a disable. Clear once, then
            # retry the normal safety-checked enable.
            self.reenable_pending = True
            self.nav_state = 'CLEARING_FAULT'
            self.get_logger().warn(
                'clearing latched bridge fault before enable: %s' % self.bridge_fault)
            self._request_bridge_enable(False)
            return
        reasons, _ = self._evaluate()
        if reasons:
            self.armed = False
            self.nav_state = 'ENABLE_REFUSED'
            self.get_logger().warn('enable refused: ' + ','.join(reasons))
            return
        self.estop = False
        self.armed = True
        self.hold_until = time.monotonic() + 1.5
        self.zero_reason = 'waiting_for_goal'
        self.get_logger().info('enable requested; holding zeros for bridge handshake')
        self._request_bridge_enable(True)

    def on_enable(self, msg):
        with self._lock:
            if msg.data:
                self._try_enable()
            else:
                self.reenable_pending = False
                self.armed = False
                self.estop = False
                self.zero_reason = 'disabled'
                self._cancel_goal_locked('disable')
                self._request_bridge_enable(False)
                self._zero('disabled')

    def on_cancel_msg(self, _msg):
        with self._lock:
            self._cancel_goal_locked('console cancel')
            self._zero('goal_cancelled')

    def on_estop_msg(self, _msg):
        with self._lock:
            self.estop = True
            self.armed = False
            self.zero_reason = 'estop'
            self._cancel_goal_locked('estop')
            self._request_bridge_enable(False)
            self._zero('estop')
        self.get_logger().error('EMERGENCY STOP')

    # ---------------------------------------------------------------- status
    def publish_status(self):
        with self._lock:
            metrics = getattr(self, '_metrics', {})
            if self.estop:
                state = 'ESTOP'
            elif not self.armed:
                state = 'DISARMED'
            elif self.last_blocked:
                state = 'BLOCKED'
            else:
                state = 'ARMED'
            now = time.monotonic()
            if (self.pending_param_since is not None
                    and now - self.pending_param_since > 5.0):
                self.get_logger().error('bridge parameter request timed out')
                self.pending_param_since = None
                self.pending_param_value = None
                self.armed = False
                self.zero_reason = 'enable_timeout'
            d_now = self._goal_distance(now)
            status = {
                'state': state,
                'armed': self.armed,
                'estop': self.estop,
                'zero_reason': self.zero_reason,
                'bridge_fault': self.bridge_fault,
                'goal_active': self.goal_active,
                'nav_state': self.nav_state,
                'goal_xy': None if self.goal_xy is None else [round(v, 3) for v in self.goal_xy],
                'feedback': self.feedback,
                'reverse': self.reverse_state,
                'reverse_omega': round(self.reverse_omega, 3),
                'reverse_count': self.reverse_count,
                'goal_d_m': None if d_now is None else round(d_now, 3),
                'goal_dmin_m': None if math.isinf(self.goal_dmin) else round(self.goal_dmin, 3),
                'goal_backup': 'reversing' if self.goal_backup_state is not None else 'idle',
                'rear_m': metrics.get('rear_m'),
                'scan_age_s': None if self.scan_mono is None else round(now - self.scan_mono, 3),
                'odom_age_s': None if self.odom_mono is None else round(now - self.odom_mono, 3),
            }
            status.update(metrics)
            text = json.dumps(status, ensure_ascii=False)
            self.status_text = text
        self.status_pub.publish(String(data=text))


def main():
    rclpy.init()
    node = NavManager()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
