"""Drive one clockwise square using the guarded duplex bridge and save the SLAM map."""

import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from check_mapping import save_grid


TURN_KP = 2.5
TURN_KD = 1.4
TURN_FINISH_RAD = math.radians(2.0)
TURN_CRUISE_MAX_RADPS = .40
TURN_BRAKE_HORIZON_S = .45
TURN_STOP_HORIZON_S = .30
BRAKING_TRIAL_DEG = 39.32227651928623
BRAKING_TRIAL_MAX_RADPS = .35
BRAKING_TRIAL_MODES = ('turn-braking', 'turn-predictive')
POSITION_TOLERANCE_M = .018
TURN_TOLERANCE_RAD = .095
STANDSTILL_SECONDS = .35
STANDSTILL_TIMEOUT = 1.8


def heading_error(target, actual):
    return math.remainder(target - actual, math.tau)


def square_edges(x, y, heading, side_m=1.0):
    for i, (forward, right) in enumerate(((side_m, 0), (side_m, side_m), (0, side_m), (0, 0))):
        yield (x + forward * math.cos(heading) + right * math.sin(heading),
               y + forward * math.sin(heading) - right * math.cos(heading),
               heading - i * math.pi / 2)


def midpoint_mapping_legs(x, y, heading):
    """Closed route in the start frame: forward, clockwise loop, return."""
    for forward, right, direction in ((1.20, 0., 0), (1.20, .50, 1),
                                      (.30, .50, 2), (.30, -.50, 3),
                                      (1.20, -.50, 4), (1.20, 0., 5),
                                      (0., 0., 6)):
        yield (x + forward * math.cos(heading) + right * math.sin(heading),
               y + forward * math.sin(heading) - right * math.cos(heading),
               heading - direction * math.pi / 2)


def straight_speed(remaining, elapsed, cruise):
    return min(cruise, .05 + .20 * elapsed, max(.05, remaining))


def right_turn_speed(remaining, rightward_rate, cruise):
    # The target is fixed, so the derivative of the remaining angle is -rightward_rate.
    return min(cruise, max(0., TURN_KP * remaining - TURN_KD * rightward_rate))


def limit_for_braking(pd_speed, remaining, measured_right_rate):
    cap = max(0., remaining - TURN_FINISH_RAD) / TURN_BRAKE_HORIZON_S
    return min(pd_speed, max(0., cap - max(0., measured_right_rate - cap)))


def predicted_stop_angle(measured_right_rate):
    # Allow for command latency and the coast after sending zero.
    return max(TURN_FINISH_RAD, measured_right_rate * TURN_STOP_HORIZON_S)


class SquareRun(Node):
    def __init__(self, output, *, map_max_age=9., gyro_feedback=False):
        super().__init__('square_mapping')
        self.output = output
        self.map_max_age = map_max_age
        self.report = {'legs': [], 'passed': False}
        self.status = self.pose = self.grid = None
        self.yaw_rate = 0.
        self.gyro_sample = None
        self.status_at = self.odom_at = self.wheel_at = self.scan_at = self.map_at = 0.
        self.map_updates = 0
        self.max_map_interval = 0.
        self.forward_blocked = self.turn_blocked = True
        self.forward_stop_m = .28
        self.forward_half_width_m = .13
        self.low_front_streak = 0
        self.low_coverage_streak = 0
        self.turn_stop_m = .20
        self.stationary_since = time.monotonic()
        self.commands = self.create_publisher(Twist, '/cmd_vel_imu_commissioning', 1)
        self.enable_service = self.create_client(SetParameters, '/stage0_duplex_base_bridge/set_parameters')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(String, '/stage0/status', self.on_status, 10)
        self.create_subscription(Odometry, '/odom', self.on_wheel_odom, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if gyro_feedback:
            self.create_subscription(Imu, '/imu/data', self.on_gyro, 10)

    def on_status(self, state):
        self.status = json.loads(state.data)
        self.status_at = time.monotonic()

    def on_wheel_odom(self, odom):
        now = time.monotonic()
        self.wheel_at = now
        if abs(odom.twist.twist.linear.x) > .004 or abs(odom.twist.twist.angular.z) > .04:
            self.stationary_since = now

    def on_odom(self, odom):
        position, orientation = odom.pose.pose.position, odom.pose.pose.orientation
        pose = (position.x, position.y, 2 * math.atan2(orientation.z, orientation.w))
        yaw_rate = odom.twist.twist.angular.z
        if not all(math.isfinite(value) for value in (*pose, yaw_rate)):
            return
        self.pose, self.yaw_rate = pose, yaw_rate
        self.odom_at = time.monotonic()

    def on_gyro(self, imu):
        z = imu.angular_velocity.z
        if imu.header.frame_id == 'base_link' and math.isfinite(z):
            self.gyro_sample = (Time.from_msg(imu.header.stamp), -z)

    def measured_right_rate(self):
        if self.count_publishers('/imu/data') != 1 or self.gyro_sample is None:
            raise RuntimeError('braking trial requires one body gyro publisher and a sample')
        stamp, rate = self.gyro_sample
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if not -.025 <= age <= .25:
            raise RuntimeError(f'body gyro age {age:.3f}s is outside braking trial limits')
        return rate

    def on_scan(self, scan):
        if scan.header.frame_id != 'laser_link':
            return
        ahead = valid_returns = 0
        self.forward_blocked = self.turn_blocked = False
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance < scan.range_max:
                continue
            valid_returns += 1
            angle = scan.angle_min + index * scan.angle_increment
            x, y = .035 + distance * math.cos(angle), distance * math.sin(angle)
            ahead += abs(math.remainder(angle, math.tau)) < math.pi / 4
            self.forward_blocked |= 0 <= x < self.forward_stop_m and abs(y) < self.forward_half_width_m
            self.turn_blocked |= x*x + y*y < self.turn_stop_m**2
        self.low_front_streak = self.low_front_streak + 1 if ahead < 12 else 0
        self.forward_blocked |= self.low_front_streak >= 3
        self.low_coverage_streak = self.low_coverage_streak + 1 if valid_returns < 50 else 0
        self.turn_blocked |= self.low_coverage_streak >= 3
        self.scan_stamp = Time.from_msg(scan.header.stamp)
        self.scan_at = time.monotonic()

    def on_map(self, grid):
        self.grid = grid
        now = time.monotonic()
        if self.map_updates:
            self.max_map_interval = max(self.max_map_interval, now - self.map_at)
        self.map_at = now
        self.map_updates += 1

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=.02)
        return False

    def gate(self):
        return (self.status or {}).get('command_gate', {})

    def check(self, *, actuating=True):
        now = time.monotonic()
        if (not self.status or self.status['state'] != 'READY' or now-self.status_at > 1.5
                or self.gate().get('enabled') != actuating or self.gate().get('state') == 'FAULT'):
            raise RuntimeError(f'bridge fault/unavailable: {self.status}')
        for stream, last, limit in (('filtered odometry', self.odom_at, .25),
                                    ('wheel odometry', self.wheel_at, .25), ('lidar', self.scan_at, .35),
                                    ('map', self.map_at, self.map_max_age)):
            if now - last > limit:
                raise RuntimeError(f'{stream} update stale for {now-last:.3f}s (limit {limit}s)')
        if self.grid is None:
            raise RuntimeError('map has not been received')
        if self.count_publishers('/cmd_vel_imu_commissioning') != 1:
            raise RuntimeError('unexpected wheel command publisher')

    def enable_motion(self, value):
        request = SetParameters.Request()
        request.parameters = [Parameter('enable_motion', Parameter.Type.BOOL, value).to_parameter_msg()]
        result = self.enable_service.call_async(request)
        if not self.spin_until(result.done, 2):
            raise RuntimeError('bridge enable/disable request timed out')
        if not result.result().results[0].successful:
            raise RuntimeError(result.result().results[0].reason)

    def command(self, vx=0., wz=0.):
        command = Twist()
        command.linear.x = vx
        command.angular.z = wz
        self.commands.publish(command)
        self.spin_until(lambda: False, .025)

    def stop_and_check(self):
        start = time.monotonic()
        while time.monotonic() - start < STANDSTILL_TIMEOUT:
            self.command()
            self.check()
            if time.monotonic() - max(start, self.stationary_since) >= STANDSTILL_SECONDS:
                return
        raise RuntimeError('wheel odometry did not confirm standstill')

    def arm_motion(self):
        requested_at = time.monotonic()
        self.enable_motion(True)
        end = time.monotonic() + 3
        while time.monotonic() < end and rclpy.ok():
            self.command()
            gate = self.gate()
            if (self.status_at >= requested_at and gate.get('state') == 'IDLE' and gate.get('enabled')
                    and (gate.get('mcu') or {}).get('state') == 1):
                self.check()
                return
        raise RuntimeError('bridge zero-speed handshake failed')

    def reset_wheel_pi(self):
        # The MCU resets its wheel PI when the permit expires and again on the zero handshake.
        # Call only after stop_and_check() completed a planned segment.
        self.check()
        stopped_pose = self.pose
        disabled_at = time.monotonic()
        self.enable_motion(False)

        def check_stopped_pose():
            if (math.dist(stopped_pose[:2], self.pose[:2]) > POSITION_TOLERANCE_M
                    or abs(heading_error(stopped_pose[2], self.pose[2])) > TURN_TOLERANCE_RAD):
                raise RuntimeError('position or heading changed during wheel PI reset')

        def permit_expired():
            check_stopped_pose()
            gate = self.gate()
            mcu = gate.get('mcu') or {}
            return (self.status_at >= disabled_at and gate.get('state') == 'DISABLED'
                    and mcu.get('state') == 2 and mcu.get('received', 0.) >= disabled_at)

        if not self.spin_until(permit_expired, 2.5):
            raise RuntimeError('wheel PI reset: MCU did not acknowledge permit expiry')
        # Releasing retained PI output can briefly unload the drivetrain.
        # Measure a new quiet interval while the MCU permit remains expired.
        expiry_confirmed_at = time.monotonic()

        def settled_after_expiry():
            self.check(actuating=False)
            check_stopped_pose()
            mcu = self.gate().get('mcu') or {}
            if mcu.get('state') != 2:
                raise RuntimeError('MCU permit changed before PI reset finished')
            quiet_for = time.monotonic() - max(expiry_confirmed_at, self.stationary_since)
            return quiet_for >= STANDSTILL_SECONDS

        if not self.spin_until(settled_after_expiry, STANDSTILL_TIMEOUT):
            raise RuntimeError('wheels did not settle after PI reset')
        expired_count = self.gate()['mcu']['count']
        self.arm_motion()
        return [expired_count, self.gate()['mcu']['count']]

    def drive_edge(self, x, y, heading, cruise, telemetry=None):
        c, s = math.cos(heading), math.sin(heading)
        start = time.monotonic()
        end = start + max(15., math.dist((self.pose[0], self.pose[1]), (x, y)) / cruise * 2. + 5.)
        while time.monotonic() < end:
            self.check()
            px, py, yaw = self.pose
            remaining = (x-px)*c + (y-py)*s
            lateral = (px-x)*(-s) + (py-y)*c
            error = heading_error(heading - math.atan2(lateral, .45), yaw)
            elapsed = time.monotonic() - start
            if telemetry is not None:
                telemetry['max_cross_track_m'] = max(telemetry['max_cross_track_m'], abs(lateral))
                if elapsed <= 2.:
                    yaw_error = math.degrees(abs(heading_error(heading, yaw)))
                    telemetry['max_heading_error_first_2s_deg'] = max(
                        telemetry['max_heading_error_first_2s_deg'], yaw_error)
            if abs(lateral) > .16 or abs(error) > .55:
                raise RuntimeError('car deviated from its square edge')
            if remaining <= POSITION_TOLERANCE_M:
                self.stop_and_check()
                return
            if self.forward_blocked or self.turn_blocked:
                raise RuntimeError('lidar found insufficient forward clearance')
            speed = straight_speed(remaining, elapsed, cruise)
            self.command(speed, max(-.2, min(.2, 1.2 * error)))
        raise RuntimeError('straight segment timed out')

    def turn_right(self, target, cruise, telemetry=None, *, settled_tolerance=TURN_TOLERANCE_RAD,
                   braking_mode=None):
        start = time.monotonic()
        start_heading = self.pose[2]
        end = start + 16
        predictive = braking_mode == 'turn-predictive'
        while time.monotonic() < end:
            self.check()
            elapsed = time.monotonic() - start
            yaw = self.pose[2]
            if telemetry is not None and heading_error(start_heading, yaw) >= math.radians(2.):
                telemetry.setdefault('time_to_2_deg_s', elapsed)
            remaining = -heading_error(target, yaw)
            stop_angle = TURN_FINISH_RAD
            if predictive:
                measured_rate = self.measured_right_rate()
                stop_angle = predicted_stop_angle(measured_rate)
            if remaining <= stop_angle:
                if telemetry is not None:
                    telemetry['turn_command_s'] = elapsed
                    if predictive:
                        telemetry['stop_trigger'] = {
                            'mono_s': start + elapsed,
                            'remaining_deg': math.degrees(remaining),
                            'stop_angle_deg': math.degrees(stop_angle),
                            'measured_rate_deg_s': math.degrees(measured_rate),
                        }
                self.stop_and_check()
                if telemetry is not None:
                    telemetry['coast_deg'] = math.degrees(heading_error(yaw, self.pose[2]))
                    telemetry['settled_s'] = time.monotonic() - start
                if abs(heading_error(target, self.pose[2])) > settled_tolerance:
                    raise RuntimeError('settled heading outside right-turn tolerance')
                return
            if self.turn_blocked:
                raise RuntimeError('lidar found insufficient turning clearance')
            speed = cruise if predictive else right_turn_speed(remaining, -self.yaw_rate, cruise)
            if braking_mode == 'turn-braking':
                measured_rate = self.measured_right_rate()
                limited_speed = limit_for_braking(speed, remaining, measured_rate)
                if telemetry is not None and limited_speed < speed:
                    telemetry.setdefault('first_braking_limit', {
                        'mono_s': start + elapsed,
                        'remaining_deg': math.degrees(remaining),
                        'measured_rate_deg_s': math.degrees(measured_rate),
                        'pd_radps': speed,
                        'limited_radps': limited_speed,
                    })
                speed = limited_speed
            self.command(wz=-speed)
        raise RuntimeError('right turn timed out')

    def ready(self):
        return (self.status and self.status['state'] == 'READY' and self.pose and self.grid and self.wheel_at
                and self.scan_at and self.enable_service.service_is_ready()
                and self.buffer.can_transform('map', 'laser_link', Time())
                and self.buffer.can_transform('odom', 'laser_link', self.scan_stamp))

    def turn_90(self, turn_cruise):
        start = self.pose
        target_heading = start[2] - math.pi / 2
        turn = self.report['right_turn'] = {'start': start}
        print('Turning right 90 degrees', flush=True)
        self.turn_right(target_heading, turn_cruise, turn)
        turn['end'] = self.pose
        turn['rotation_deg'] = math.degrees(heading_error(start[2], self.pose[2]))
        turn['heading_error_deg'] = math.degrees(abs(heading_error(target_heading, self.pose[2])))
        turn['within_2_deg'] = turn['heading_error_deg'] <= math.degrees(TURN_FINISH_RAD)
        print(json.dumps({'right_turn': turn}), flush=True)
        return target_heading

    def trial_turn_braking(self, cruise, mode):
        start = self.pose
        target = start[2] - math.radians(BRAKING_TRIAL_DEG)
        predictive = mode == 'turn-predictive'
        trial = self.report['right_turn'] = {
            'start': start,
            'requested_right_deg': BRAKING_TRIAL_DEG,
            'brake_horizon_s': TURN_STOP_HORIZON_S if predictive else TURN_BRAKE_HORIZON_S,
            'braking_rate_source': '/imu/data',
        }
        strategy = 'predictive stop' if predictive else 'gyro braking limit'
        print(f'Turning right {BRAKING_TRIAL_DEG:.2f} degrees with {strategy}', flush=True)
        self.turn_right(target, cruise, trial, braking_mode=mode)

    def drive_corner(self, distance, linear_cruise, turn_cruise):
        target_heading = self.turn_90(turn_cruise)
        turn = self.report['right_turn']
        turn['pi_reset_after_turn'] = self.reset_wheel_pi()
        self.drive_straight(distance, target_heading, linear_cruise)

    def drive_straight(self, distance, heading, linear_cruise):
        straight = self.report['straight'] = {
            'start': self.pose,
            'target_m': distance,
            'max_cross_track_m': 0.,
            'max_heading_error_first_2s_deg': 0.,
        }
        x, y, _ = self.pose
        print(f'Driving forward {distance:g} m', flush=True)
        self.drive_edge(x + distance * math.cos(heading), y + distance * math.sin(heading),
                        heading, linear_cruise, straight)
        straight['end'] = self.pose
        straight['distance_m'] = math.dist(straight['start'][:2], self.pose[:2])
        print(json.dumps({'straight': straight}), flush=True)

    def drive_square(self, side_m, linear_cruise, turn_cruise):
        edges = square_edges(*self.report['start'], side_m)
        for index, (x, y, yaw) in enumerate(edges, 1):
            leg = {'edge': index, 'target_xy': (x, y), 'start': self.pose}
            self.report['legs'].append(leg)
            print(f'Edge {index}/4: driving {side_m:g} m', flush=True)
            self.drive_edge(x, y, yaw, linear_cruise)
            leg['corner'] = self.pose
            print(f'Edge {index}/4: corner reached, turning right', flush=True)
            leg['pi_reset_before_turn'] = self.reset_wheel_pi()
            self.turn_right(yaw - math.pi / 2, turn_cruise)
            leg['after_turn'] = self.pose
            if index < 4:
                leg['pi_reset_after_turn'] = self.reset_wheel_pi()
            print(json.dumps(leg), flush=True)
        self.report['return_error_m'] = math.dist(self.pose[:2], self.report['start'][:2])
        self.report['return_yaw_error_deg'] = math.degrees(
            abs(heading_error(self.report['start'][2], self.pose[2])))
        if self.report['return_error_m'] > .12:
            raise RuntimeError('square ended outside its return tolerance')

    def drive_midpoint_route(self, linear_cruise, turn_cruise):
        start = self.report['start']
        legs = list(midpoint_mapping_legs(*start))
        for index, (x, y, heading) in enumerate(legs):
            leg = {'edge': index + 1, 'target_xy': (x, y), 'start': self.pose,
                   'max_cross_track_m': 0., 'max_heading_error_first_2s_deg': 0.}
            self.report['legs'].append(leg)
            if index:
                self.reset_wheel_pi()
                self.turn_right(heading, turn_cruise)
                self.reset_wheel_pi()
            self.drive_edge(x, y, heading, linear_cruise, leg)
            leg['end'] = self.pose
        self.report['return_error_m'] = math.dist(self.pose[:2], start[:2])
        if self.report['return_error_m'] > .12:
            raise RuntimeError('mapping route ended outside its return tolerance')

    def drive_left_square(self, side_m, linear_cruise, turn_cruise):
        start = self.report['start']
        sx, sy, heading = start
        for index, (forward, left) in enumerate(((side_m, 0.), (side_m, side_m),
                                                  (0., side_m), (0., 0.))):
            x = sx + forward * math.cos(heading) - left * math.sin(heading)
            y = sy + forward * math.sin(heading) + left * math.cos(heading)
            direction = heading + index * math.pi / 2
            leg = {'edge': index + 1, 'target_xy': (x, y), 'start': self.pose,
                   'max_cross_track_m': 0., 'max_heading_error_first_2s_deg': 0.}
            self.report['legs'].append(leg)
            self.drive_edge(x, y, direction, linear_cruise, leg)
            self.reset_wheel_pi()
            self.turn_left(direction + math.pi / 2, turn_cruise)
            if index < 3:
                self.reset_wheel_pi()
            leg['end'] = self.pose
        self.report['return_error_m'] = math.dist(self.pose[:2], start[:2])
        if self.report['return_error_m'] > .12:
            raise RuntimeError('mapping route ended outside its return tolerance')

    def turn_left(self, target, cruise):
        end = time.monotonic() + 16.
        while time.monotonic() < end:
            self.check()
            remaining = heading_error(target, self.pose[2])
            if remaining <= TURN_FINISH_RAD:
                self.stop_and_check()
                if abs(heading_error(target, self.pose[2])) > TURN_TOLERANCE_RAD:
                    raise RuntimeError('settled heading outside left-turn tolerance')
                return
            if self.turn_blocked:
                raise RuntimeError('lidar found insufficient turning clearance')
            self.command(wz=right_turn_speed(remaining, self.yaw_rate, cruise))
        raise RuntimeError('left turn timed out')

    def run(self, mode, side_m, check_seconds):
        actuate = mode != 'check'
        braking_trial = mode in BRAKING_TRIAL_MODES
        with (self.output / 'bridge_config.yaml').open(encoding='utf-8') as settings:
            limits = yaml.safe_load(settings)['stage0_duplex_base_bridge']['ros__parameters']
        linear_cruise = min(.08 if mode in ('midpoint', 'left-square') else .15, limits['wheel_limit_mps'])
        turn_cruise = min(TURN_CRUISE_MAX_RADPS, limits['angular_limit_radps'],
                          2 * limits['wheel_limit_mps'] / limits['track_m'])
        if braking_trial:
            turn_cruise = min(turn_cruise, BRAKING_TRIAL_MAX_RADPS)
            if limits['enable_motion'] is not False:
                raise RuntimeError('braking trial config must start with the motor gate disabled')
        self.report['side_m'] = side_m
        self.report['maneuver'] = 'right_turn_then_straight' if mode == 'corner' else mode
        self.report['pose_source'] = '/odometry/filtered'
        self.report['linear_cruise_mps'] = linear_cruise
        self.report['turn_cruise_radps'] = turn_cruise
        if mode != 'turn-predictive':
            self.report.update(turn_kp=TURN_KP, turn_kd=TURN_KD)
        self.report['turn_finish_deg'] = math.degrees(TURN_FINISH_RAD)
        if not self.spin_until(lambda: self.ready() or (self.status and self.status.get('fault')), 20):
            raise RuntimeError(f'preflight: mapping, scan TF or bridge not ready: {self.status}')
        if self.status.get('fault'):
            raise RuntimeError(f"preflight: bridge fault: {self.status['fault']}")
        save_grid(self.grid, self.output / 'initial')
        self.report['start_clearance'] = not self.turn_blocked and (
            braking_trial or mode in ('corner', 'turn') or not self.forward_blocked)
        if actuate and not self.report['start_clearance']:
            raise RuntimeError('preflight: lidar found insufficient start clearance')
        self.report['start'] = self.pose
        self.report['preflight_ready'] = True
        if not actuate:
            if not self.spin_until(lambda: self.map_updates >= 3, 10) or self.max_map_interval > 4.5:
                raise RuntimeError('SLAM map refresh check failed')
            self.report['map_refresh_verified'] = True
            observation_start = time.monotonic()
            if check_seconds:
                print(f'Observing with motors disabled for {check_seconds:g} s', flush=True)
            while time.monotonic() - observation_start < check_seconds and rclpy.ok():
                self.check(actuating=False)
                rclpy.spin_once(self, timeout_sec=.05)
            self.report['observed_seconds'] = time.monotonic() - observation_start
            return
        if not self.spin_until(lambda: self.map_updates >= 2, 6) or self.max_map_interval > 4.5:
            raise RuntimeError('SLAM map did not refresh within its configured period')
        if braking_trial:
            self.check(actuating=False)
            self.measured_right_rate()
            if self.turn_blocked or time.monotonic() - self.stationary_since < STANDSTILL_SECONDS:
                raise RuntimeError('braking trial requires turn clearance and a stationary start')
        try:
            self.arm_motion()
            if mode == 'corner':
                self.drive_corner(side_m, linear_cruise, turn_cruise)
            elif mode == 'turn':
                self.turn_90(turn_cruise)
            elif braking_trial:
                self.trial_turn_braking(turn_cruise, mode)
            elif mode == 'straight':
                self.drive_straight(side_m, self.pose[2], linear_cruise)
            elif mode == 'midpoint':
                self.drive_midpoint_route(linear_cruise, turn_cruise)
            elif mode == 'left-square':
                self.drive_left_square(side_m, linear_cruise, turn_cruise)
            else:
                self.drive_square(side_m, linear_cruise, turn_cruise)
            self.report['passed'] = True
        except Exception as exc:
            self.report['motion_fault'] = str(exc)
            raise
        finally:
            try:
                end = time.monotonic() + .4
                while rclpy.ok() and time.monotonic() < end:
                    self.command()
                if rclpy.ok() and self.enable_service.service_is_ready():
                    self.enable_motion(False)
            except Exception as exc:
                self.report['shutdown_fault'] = str(exc)
                if 'motion_fault' not in self.report:
                    raise
        if self.report['passed']:
            map_updates_at_stop = self.map_updates
            if not self.spin_until(lambda: self.map_updates > map_updates_at_stop, 5):
                raise RuntimeError('final SLAM map refresh was not received')


if __name__ == '__main__':
    args_parser = argparse.ArgumentParser(description=__doc__)
    args_parser.add_argument('output', type=Path)
    modes = args_parser.add_mutually_exclusive_group()
    modes.add_argument('--run', dest='mode', action='store_const', const='square')
    modes.add_argument('--midpoint', dest='mode', action='store_const', const='midpoint',
                       help='run the bounded midpoint-start closed mapping route')
    modes.add_argument('--left-square', dest='mode', action='store_const', const='left-square',
                       help='run a counterclockwise square from an inset right corner')
    modes.add_argument('--corner', dest='mode', action='store_const', const='corner',
                       help='test one right turn followed by a short drive')
    modes.add_argument('--straight', dest='mode', action='store_const', const='straight',
                       help='test a short drive in the current heading')
    modes.add_argument('--turn', dest='mode', action='store_const', const='turn',
                       help='test one right turn without a straight segment')
    modes.add_argument('--turn-braking', dest='mode', action='store_const', const='turn-braking',
                       help='test the gyro braking limit in one 39.32-degree right turn')
    modes.add_argument('--turn-predictive', dest='mode', action='store_const', const='turn-predictive',
                       help='test steady-speed turning and a predicted stop for one 39.32-degree right turn')
    args_parser.set_defaults(mode='check')
    args_parser.add_argument('--side-m', type=float)
    args_parser.add_argument('--check-seconds', type=float, default=0.)
    arguments = args_parser.parse_args()
    default_side = .4 if arguments.mode in ('corner', 'straight') else 1.
    side_m = arguments.side_m if arguments.side_m is not None else default_side
    if not .05 <= side_m <= (1.20 if arguments.mode == 'left-square' else 1.0):
        args_parser.error('--side-m outside bounded range for selected mode')
    if not 0. <= arguments.check_seconds <= 100. or (arguments.mode != 'check' and arguments.check_seconds):
        args_parser.error('--check-seconds is only for stationary checks and must be between 0 and 100')
    rclpy.init()
    braking_trial = arguments.mode in BRAKING_TRIAL_MODES
    run = SquareRun(arguments.output, gyro_feedback=braking_trial)
    try:
        run.run(arguments.mode, side_m, arguments.check_seconds)
    except Exception as exc:
        run.report['fault'] = str(exc)
        run.report['passed'] = False
        raise
    finally:
        if run.grid is not None:
            save_grid(run.grid, run.output / 'final')
        if braking_trial and (trial := run.report.get('right_turn')):
            trial['end'] = run.pose
            trial['right_deg'] = math.degrees(heading_error(trial['start'][2], run.pose[2]))
            trial['heading_error_deg'] = trial['right_deg'] - trial['requested_right_deg']
            trial['odom_drift_m'] = math.dist(trial['start'][:2], run.pose[:2])
            trial['within_2_deg'] = abs(trial['heading_error_deg']) <= math.degrees(TURN_FINISH_RAD)
            run.report['passed'] &= trial['within_2_deg'] and trial['odom_drift_m'] <= .045
        run.report['end'] = run.pose
        run.report['map_updates'] = run.map_updates
        run.report['max_map_interval_s'] = run.max_map_interval
        (run.output / 'square.json').write_text(json.dumps(run.report, indent=2))
        run.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if braking_trial and not run.report['passed']:
        raise SystemExit(2)
