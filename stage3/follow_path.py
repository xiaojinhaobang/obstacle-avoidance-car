"""Run short, clearance-checked FollowPath trials with optional right turns."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path as PathMessage
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.srv import GetCostmap
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict

from check_localization import yaw
from check_planning import PATH_HALF_WIDTH_M, SINGLE_ALIGNMENT_RAD, check_pose_path, clear_straight_path
from square_mapping import SquareRun, TURN_STOP_HORIZON_S, TURN_TOLERANCE_RAD, heading_error


GOAL = (.60, 0.)
INPUT_TOPIC = '/stage3/follow_cmd'
MAX_LINEAR = .10
MAX_ANGULAR = .35


def path_digest(path):
    # CDR serialization can leave alignment padding unspecified.
    content = json.dumps(message_to_ordereddict(path), sort_keys=True, separators=(',', ':'),
                         allow_nan=False)
    return hashlib.sha256(content.encode('utf-8')).hexdigest()


def distance_to_path(point, path):
    x, y = point
    distances = []
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        fraction = ((x - ax) * dx + (y - ay) * dy) / length_sq if length_sq else 0.
        t = max(0., min(1., fraction))
        distances.append(math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return min(distances)


class Trial(SquareRun):
    def __init__(self, output, *, cancel_requested=None, task_feedback=None, gyro_feedback=False):
        super().__init__(output, map_max_age=math.inf, gyro_feedback=gyro_feedback)
        self.report = {'passed': False, 'motion_requested': False, 'trajectory': []}
        self.started_at = time.monotonic()
        self.wheel_nonzero = self.wheel_zero_streak = 0
        self.latest_command = None
        self.command_at = 0.
        self.cancel_requested = cancel_requested
        self.task_feedback = task_feedback
        self.poses_remaining = 0
        self.feedback_at = 0.
        self.motion_isolated = True
        self.plan_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.track_client = ActionClient(self, FollowPath, '/follow_path')
        self.get_costmap = self.create_client(GetCostmap, '/global_costmap/get_costmap')
        self.create_subscription(Twist, INPUT_TOPIC, self.on_controller_command, 1)

    def on_wheel_odom(self, odom):
        super().on_wheel_odom(odom)
        twist = odom.twist.twist
        if twist.linear.x == 0. and twist.angular.z == 0.:
            self.wheel_zero_streak += 1
        else:
            self.wheel_zero_streak = 0
            self.wheel_nonzero += 1

    def on_controller_command(self, command):
        self.latest_command = command
        self.command_at = time.monotonic()

    def check_cancel(self):
        if self.cancel_requested is not None and self.cancel_requested():
            raise RuntimeError('navigation task interrupted')

    def check(self, *, actuating=True):
        if actuating:
            self.check_cancel()
        super().check(actuating=actuating)

    def arm_motion(self):
        self.check_cancel()
        self.motion_isolated = False
        super().arm_motion()

    def command(self, vx=0., wz=0.):
        if vx or wz:
            self.check_cancel()
            if self.task_feedback is not None and time.monotonic() - self.feedback_at >= .2:
                self.send_task_feedback()
        super().command(vx, wz)

    def send_task_feedback(self):
        if self.task_feedback is not None:
            self.task_feedback(self.map_pose(), self.poses_remaining)
            self.feedback_at = time.monotonic()

    def start_phase(self, name, remaining):
        self.check_cancel()
        self.phase = name
        self.poses_remaining = remaining
        self.send_task_feedback()

    def check_motion_bounds(self, initial_pose, deadline, distance_limit):
        if time.monotonic() >= deadline:
            raise RuntimeError('FollowPath deadline exceeded')
        if self.forward_blocked or self.turn_blocked:
            raise RuntimeError('lidar clearance guard triggered')
        if self.count_publishers(INPUT_TOPIC) != 1:
            raise RuntimeError('FollowPath command source is not unique')
        distance = math.dist(initial_pose[:2], self.pose[:2])
        if distance > distance_limit:
            raise RuntimeError(f'odometry displacement {distance:.3f} m exceeded {distance_limit:.2f} m')
        angle = abs(heading_error(initial_pose[2], self.pose[2]))
        if angle > .45:
            raise RuntimeError(f'heading changed {math.degrees(angle):.1f} deg, exceeding 25.8 deg')

    def await_result(self, future, timeout=6.):
        if not self.spin_until(future.done, timeout):
            raise RuntimeError('Nav2 request timed out')
        return future.result()

    def map_pose(self):
        transform = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        return (transform.translation.x, transform.translation.y, yaw(transform.rotation))

    def sample(self):
        row = {'elapsed_s': time.monotonic() - self.started_at, 'phase': self.phase, 'map_xy_yaw': self.map_pose(),
               'odom_xy_yaw': self.pose}
        self.report['trajectory'].append(row)
        return row

    def plan(self, target, goal_heading, distance_limits, report):
        original = None

        def request(start, goal):
            nonlocal original
            message = ComputePathToPose.Goal()
            message.planner_id = 'GridBased'
            message.goal.header.frame_id = 'map'
            message.goal.pose.position.x, message.goal.pose.position.y = goal
            message.goal.pose.orientation.z = math.sin(goal_heading / 2)
            message.goal.pose.orientation.w = math.cos(goal_heading / 2)
            handle = self.await_result(self.plan_client.send_goal_async(message))
            if not handle.accepted:
                return None, []
            response = self.await_result(handle.get_result_async())
            original = response.result.path
            return response.status, [(p.pose.position.x, p.pose.position.y) for p in original.poses]

        costs = self.await_result(self.get_costmap.call_async(GetCostmap.Request())).map
        start = self.map_pose()
        report['start_map_xy_yaw'] = start
        check_pose_path(report, start[:2], target, self.grid, costs, request)
        chord_heading = math.atan2(target[1] - start[1], target[0] - start[0])
        distance = math.dist(start[:2], target)
        if (not report['path_usable'] or report['start_map_value'] != 0
                or report['start_cost'] >= 253 or original.header.frame_id != 'map'
                or report['path_goal_error_m'] > 1e-6
                or not distance_limits[0] <= distance <= distance_limits[1]
                or abs(heading_error(chord_heading, start[2])) > .35):
            raise RuntimeError('planner path or live start is outside the forward test envelope')
        report['path_digest_format'] = 'canonical_ros_message_fields_json'
        report['planner_path_sha256'] = path_digest(original)
        points = clear_straight_path(self.grid, start[:2], target, PATH_HALF_WIDTH_M)
        if not points:
            raise RuntimeError('straight trial corridor overlaps an occupied, unknown or out-of-map cell')
        # Keep the validated planner goal and its orientation. Distribute its lateral
        # offset over the whole straight test so the controller has no end kink to chase.
        path = PathMessage(header=original.header)
        for x, y in points[:-1]:
            point = PoseStamped(header=original.header)
            point.pose.position.x, point.pose.position.y = x, y
            point.pose.orientation.z = math.sin(chord_heading / 2)
            point.pose.orientation.w = math.cos(chord_heading / 2)
            path.poses.append(point)
        path.poses.append(original.poses[-1])
        report['controller_path_points'] = points
        report['controller_path_length_m'] = distance
        report['controller_corridor_half_width_m'] = PATH_HALF_WIDTH_M
        report['controller_path_sha256'] = path_digest(path)
        return path

    def prepare(self):
        localization = json.loads((self.output / 'localization.json').read_text())
        score = localization['median_hit_fraction']
        if (localization['velocity_publishers'] or score['amcl'] < .80
                or score['amcl'] <= max(score['offset_0_5m_x'], score['offset_0_5rad_yaw']) + .20):
            raise RuntimeError('stationary scan-to-map fit or command ownership check failed')
        if not self.spin_until(lambda: self.ready() and self.plan_client.server_is_ready()
                               and self.track_client.server_is_ready()
                               and self.get_costmap.service_is_ready()
                               and self.count_publishers(INPUT_TOPIC) == 1
                               and self.count_subscribers('/cmd_vel_imu_commissioning') == 1, 12.):
            raise RuntimeError(f'controller, costmap, sensing or bridge unavailable: {self.status}')
        self.check(actuating=False)
        if self.forward_blocked or self.turn_blocked or time.monotonic() - self.stationary_since < .35:
            raise RuntimeError('lidar clearance or encoder standstill preflight failed')

    def stop_motion(self, report):
        hold_until = time.monotonic() + .4
        while time.monotonic() < hold_until:
            self.command()
        self.enable_motion(False)
        disabled_at = time.monotonic()
        if not self.spin_until(lambda: self.status_at >= disabled_at and self.gate().get('state') == 'DISABLED'
                               and (self.gate().get('mcu') or {}).get('state') == 2
                               and self.wheel_at >= disabled_at and self.wheel_zero_streak >= 8, 2.5):
            raise RuntimeError('MCU expiry and consecutive zero encoder frames were not confirmed')
        report['stopped_zero_encoder_frames'] = self.wheel_zero_streak
        self.motion_isolated = True

    def follow_leg(self, path, report, distance_limit):
        goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='short_goal')
        report['follow_goal_path_sha256'] = path_digest(goal.path)
        if report['follow_goal_path_sha256'] != report['controller_path_sha256']:
            raise RuntimeError('FollowPath goal differs from the validated controller path')
        initial_pose = self.pose
        start_wheel_frames = self.wheel_nonzero
        trajectory_start = len(self.report['trajectory'])
        handle = None
        result = None
        try:
            self.arm_motion()
            if self.forward_blocked or self.turn_blocked:
                raise RuntimeError('lidar detected a nearby obstacle after arming')
            self.sample()
            print(f'Starting {self.phase} at up to 0.10 m/s', flush=True)
            self.report['motion_requested'] = True
            action_started = time.monotonic()
            handle = self.await_result(self.track_client.send_goal_async(goal), 2.)
            report['follow_goal_accepted'] = handle.accepted
            report['follow_goal_uuid'] = bytes(handle.goal_id.uuid).hex()
            if not handle.accepted:
                raise RuntimeError('FollowPath goal was rejected')
            result = handle.get_result_async()
            until = action_started + 12.
            while not result.done():
                self.check()
                row = self.sample()
                self.check_motion_bounds(initial_pose, until, distance_limit)
                if distance_to_path(row['map_xy_yaw'][:2], report['controller_path_points']) > .14:
                    raise RuntimeError('estimated robot pose left the test corridor')
                if self.command_at < action_started or time.monotonic() - self.command_at > .15:
                    if time.monotonic() - action_started > .7:
                        raise RuntimeError('fresh controller command unavailable')
                    self.command()
                    continue
                twist = self.latest_command
                vx, wz = twist.linear.x, twist.angular.z
                if (not math.isfinite(vx) or not math.isfinite(wz) or not 0. <= vx <= MAX_LINEAR + 1e-6
                        or any((twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y))):
                    raise RuntimeError('unexpected controller velocity')
                row['forwarded_vx_wz'] = (min(vx, MAX_LINEAR), max(-MAX_ANGULAR, min(wz, MAX_ANGULAR)))
                self.command(*row['forwarded_vx_wz'])
            report['follow_status'] = result.result().status
            self.stop_and_check()
        except (Exception, KeyboardInterrupt) as exc:
            self.report['fault'] = f'{type(exc).__name__}: {exc}'
        finally:
            try:
                self.stop_motion(report)
            finally:
                if handle is not None and handle.accepted and result is not None and not result.done():
                    self.await_result(handle.cancel_goal_async(), 2.)

        report['moving_encoder_frames'] = self.wheel_nonzero - start_wheel_frames
        report['final_map_xy_yaw'] = self.sample()['map_xy_yaw']
        report['stop_error_m'] = math.dist(report['goal_xy'], report['final_map_xy_yaw'][:2])
        report['max_distance_to_plan_m'] = max(
            distance_to_path(row['map_xy_yaw'][:2], report['controller_path_points'])
            for row in self.report['trajectory'][trajectory_start:])
        report['odom_displacement_m'] = math.dist(initial_pose[:2], self.pose[:2])

    def run_trial(self, move):
        self.prepare()
        start = self.map_pose()
        if not .45 <= GOAL[0] - start[0] <= .70 or abs(start[1]) > .14 or abs(start[2]) > .26:
            raise RuntimeError('live start is outside the straight trial envelope')
        path = self.plan(GOAL, 0., (.45, .72), self.report)
        if not .45 <= self.report['path_length_m'] <= .75:
            raise RuntimeError('planner path length is outside the straight trial envelope')
        self.report['preflight_ready'] = True
        if not move:
            self.report['passed'] = True
            return
        self.started_at = time.monotonic()
        self.phase = 'straight FollowPath'
        self.follow_leg(path, self.report, .75)
        self.report['passed'] = ('fault' not in self.report
                                 and self.report.get('follow_status') == GoalStatus.STATUS_SUCCEEDED
                                 and self.report['stop_error_m'] <= .06
                                 and self.report['moving_encoder_frames'] > 0
                                 and self.report['odom_displacement_m'] >= .45)

    def pivot_right(self, heading, report, *, remaining, angle_limit, settling_tolerance=TURN_TOLERANCE_RAD,
                    predictive_stop=False):
        map_start, odom_start = self.map_pose(), self.pose
        delta = heading_error(heading, map_start[2])
        report['requested_right_deg'] = -math.degrees(delta)
        report['stopped_map_xy_yaw'] = map_start
        if not 0. < report['requested_right_deg'] <= angle_limit:
            raise RuntimeError(f'remaining right turn of {report["requested_right_deg"]:.1f} deg is outside (0, {angle_limit:g}]')
        if self.turn_blocked:
            raise RuntimeError('lidar found insufficient turning clearance at the stopped pose')
        if not clear_straight_path(self.grid, map_start[:2], map_start[:2], PATH_HALF_WIDTH_M):
            raise RuntimeError('stopped turn footprint is outside known free cells')
        if predictive_stop:
            self.measured_right_rate()
            report.update(brake_horizon_s=TURN_STOP_HORIZON_S, braking_rate_source='/imu/data')
        self.start_phase('right turn at stop', remaining)
        self.sample()
        try:
            self.arm_motion()
            self.report['motion_requested'] = True
            print(f'Pivoting right {report["requested_right_deg"]:.1f} degrees', flush=True)
            self.turn_right(odom_start[2] + delta, MAX_ANGULAR, report,
                            settled_tolerance=settling_tolerance,
                            braking_mode='turn-predictive' if predictive_stop else None)
        except (Exception, KeyboardInterrupt) as exc:
            self.report['fault'] = f'{type(exc).__name__}: {exc}'
        finally:
            self.stop_motion(report)
        odom_end = self.sample()['odom_xy_yaw']
        report['right_deg'] = math.degrees(heading_error(odom_start[2], odom_end[2]))
        report['heading_error_deg'] = abs(report['requested_right_deg'] - report['right_deg'])
        report['odom_drift_m'] = math.dist(odom_start[:2], odom_end[:2])
        allowed_error_deg = max(6., math.degrees(settling_tolerance))
        if 'fault' not in self.report and (report['heading_error_deg'] > allowed_error_deg
                                           or report['odom_drift_m'] > .045):
            raise RuntimeError('settled turn exceeded heading or pivot drift tolerance')

    def run_single(self, *, aligned_only=False):
        self.prepare()
        reference = json.loads((self.output / 'single_plan.json').read_text())
        if not reference['passed']:
            raise RuntimeError('single-goal planning and clearance checks did not pass')
        target = tuple(reference['goal_xy'])
        start = self.map_pose()
        if (math.hypot(*start[:2]) > .15 or not .45 <= math.dist(start[:2], target) <= .85
                or not clear_straight_path(self.grid, start[:2], target, PATH_HALF_WIDTH_M)):
            raise RuntimeError('live start or route is outside the diagonal trial envelope')
        heading = math.atan2(target[1] - start[1], target[0] - start[0])
        self.report.update(target_xy=target, route_xy=[start[:2], target],
                           preflight_ready=True, turn={}, travel={})
        self.started_at = time.monotonic()
        alignment_error = abs(heading_error(heading, start[2]))
        self.report['alignment_error_deg'] = math.degrees(alignment_error)
        self.report['alignment_required'] = alignment_error > SINGLE_ALIGNMENT_RAD
        if self.report['alignment_required']:
            if aligned_only:
                raise RuntimeError('current heading exceeds the single-goal tracking entry tolerance')
            self.pivot_right(heading, self.report['turn'], remaining=2, angle_limit=60.,
                             settling_tolerance=SINGLE_ALIGNMENT_RAD, predictive_stop=True)
        if 'fault' in self.report:
            return
        travel = self.report['travel']
        path = self.plan(target, heading, (.45, .85), travel)
        self.start_phase('single-goal FollowPath', 1)
        self.follow_leg(path, travel, .95)
        self.report['passed'] = ('fault' not in self.report
                                 and travel['follow_status'] == GoalStatus.STATUS_SUCCEEDED
                                 and travel['stop_error_m'] <= .06
                                 and travel['moving_encoder_frames'] > 0
                                 and travel['odom_displacement_m'] >= .40)

    def run_corner(self, reference=None):
        self.check_cancel()
        self.prepare()
        if reference is None:
            reference = json.loads((self.output / 'corner_plan.json').read_text())
        if not reference['passed']:
            raise RuntimeError('live corner plan and clearance checks did not pass')
        via, target = tuple(reference['corner_xy']), tuple(reference['goal_xy'])
        self.report['route_xy'] = reference['route_xy']
        self.started_at = time.monotonic()
        first, turn, second = {}, {}, {}
        self.report.update(first_leg=first, turn=turn, second_leg=second)
        start = self.map_pose()
        first_heading = math.atan2(via[1] - start[1], via[0] - start[0])
        final_heading = math.atan2(target[1] - via[1], target[0] - via[0])
        leg = self.plan(via, first_heading, (.10, .30), first)
        self.report['preflight_ready'] = True
        self.start_phase('first leg to corner', 3)
        self.follow_leg(leg, first, .35)
        if 'fault' in self.report:
            return
        if (first['follow_status'] != GoalStatus.STATUS_SUCCEEDED or first['stop_error_m'] > .055
                or first['moving_encoder_frames'] == 0 or first['odom_displacement_m'] < .065):
            raise RuntimeError('first leg did not reach and stop at the corner')

        # Recompute the remaining angle from the measured heading after stopping.
        self.pivot_right(final_heading, turn, remaining=2, angle_limit=110.)
        if 'fault' in self.report:
            return

        self.start_phase('second leg to goal', 1)
        leg = self.plan(target, final_heading, (.34, .55), second)
        self.follow_leg(leg, second, .62)
        self.report['passed'] = ('fault' not in self.report
                                 and second['follow_status'] == GoalStatus.STATUS_SUCCEEDED
                                 and second['stop_error_m'] <= .06
                                 and second['moving_encoder_frames'] > 0
                                 and second['odom_displacement_m'] >= .29)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--run', action='store_true')
    modes.add_argument('--corner-run', action='store_true')
    modes.add_argument('--single-run', action='store_true')
    parser.add_argument('--aligned-only', action='store_true')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    trial = Trial(args.output, gyro_feedback=args.single_run and not args.aligned_only)
    try:
        if args.corner_run:
            trial.run_corner()
        elif args.single_run:
            trial.run_single(aligned_only=args.aligned_only)
        else:
            trial.run_trial(args.run)
    except (Exception, KeyboardInterrupt) as exc:
        key = 'stop_verification_fault' if 'fault' in trial.report else 'fault'
        trial.report[key] = f'{type(exc).__name__}: {exc}'
    finally:
        (args.output / 'report.json').write_text(json.dumps(trial.report, indent=2))
        path_fields = ('trajectory', 'path_points', 'controller_path_points')
        summary = {k: v for k, v in trial.report.items() if k not in path_fields}
        for name in ('first_leg', 'second_leg', 'travel'):
            if name in summary:
                summary[name] = {k: v for k, v in summary[name].items() if k not in path_fields}
        print(json.dumps(summary),
              flush=True)
        trial.destroy_node()
        rclpy.shutdown()
    return 0 if trial.report['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
