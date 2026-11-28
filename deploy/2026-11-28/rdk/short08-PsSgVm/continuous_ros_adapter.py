"""ROS adapter candidate for the continuous bypass task.

The adapter reuses the existing Trial node and its sensor, command, and stop
gates. A launcher must supply the real ROS graph, localization evidence, and a
configured global obstacle layer. This module does not start the graph.
"""
import math
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from rclpy.time import Time

from continuous_replan import TRACKING_OFFSET_LIMIT_M, StoppedReplanner
from follow_path import INPUT_TOPIC, Trial, distance_to_path, path_digest


class ContinuousAdapter(Trial):
    SHORT_STRAIGHT_SPEED_MPS = .08
    LONG_ARC_PATH_M = 1.30
    LONG_ARC_TRAVEL_M = 1.40
    LONG_ARC_TIMEOUT_S = 40.

    def __init__(self, output, *, cancel_requested=None):
        super().__init__(output, cancel_requested=cancel_requested, gyro_feedback=True)
        self.replanner = StoppedReplanner(self)
        self.current_scan = None
        self.last_stop_stamp_ns = None
        self.path_digest = None
        self.active_handle = None
        self.active_result = None
        self.goal_request = None
        self.ekf_wheel_input_at = 0.
        self.wheel_twist = None
        self.create_subscription(Odometry, '/stage1/odom_candidate', self.on_ekf_wheel_input, 10)

    def on_wheel_odom(self, odom):
        super().on_wheel_odom(odom)
        twist = odom.twist.twist
        self.wheel_twist = (twist.linear.x, twist.angular.z)

    def on_ekf_wheel_input(self, msg):
        if math.isfinite(msg.twist.twist.linear.x):
            self.ekf_wheel_input_at = time.monotonic()

    def on_scan(self, scan):
        super().on_scan(scan)
        if scan.header.frame_id == 'laser_link':
            self.current_scan = scan

    def prepare_approach(self, goal, *, default_distance=.30):
        if not self.spin_until(self.fresh_approach_odometry, 4.):
            raise RuntimeError('Fresh wheel, EKF wheel input or filtered odometry unavailable')
        self.prepare()
        start = self.map_pose()
        target = ((start[0] + default_distance * math.cos(start[2]),
                   start[1] + default_distance * math.sin(start[2]))
                  if goal is None else (goal.pose.position.x, goal.pose.position.y))
        direction = math.atan2(target[1] - start[1], target[0] - start[0])
        if abs(math.remainder(direction - start[2], math.tau)) > .20:
            raise RuntimeError('Initial goal is not aligned with vehicle heading')
        distance = math.dist(start[:2], target)
        if distance <= 0 or distance > 1.0:
            raise RuntimeError('Initial approach distance outside trial envelope')
        self.report['approach_target'] = dict(start_xy_yaw=start, target_xy=target,
                                              travel_limit_m=min(distance, .40))
        return distance

    def prepare_short_straight(self, *, distance_m=.25):
        from nav2_msgs.srv import GetCostmap
        from continuous_path_check import check_straight_rectangle

        distance = self.prepare_approach(None, default_distance=distance_m)
        client = self.replanner.costmap
        cost = self.await_result(client.call_async(GetCostmap.Request()), 2.).map
        grid = self.grid
        start = self.map_pose()
        target = (start[0] + distance * math.cos(start[2]), start[1] + distance * math.sin(start[2]))
        now = self.get_clock().now().nanoseconds
        age = (now - Time.from_msg(cost.header.stamp).nanoseconds) / 1e9
        if grid.header.frame_id != 'map' or cost.header.frame_id != 'map' or not 0 <= age <= 1.:
            raise RuntimeError('Fresh map-frame costmap required')
        def geometry(w, h, info):
            return w, h, info.resolution, (info.origin.position.x, info.origin.position.y)
        g, c = grid.info, cost.metadata
        conflict = {}
        ok = check_straight_rectangle(start, distance,
                               (grid.data, geometry(g.width, g.height, g)),
                               (cost.data, geometry(c.size_x, c.size_y, c)),
                               conflict=conflict)
        self.report['short_straight'] = dict(start=start, target=target, conflict=conflict,
                                             costmap_age_s=age,
                                             speed_mps=self.SHORT_STRAIGHT_SPEED_MPS)
        if not ok:
            raise RuntimeError('Short straight swept clearance failed')
        self.check(actuating=False)
        if self.forward_blocked or self.turn_blocked or not self.fresh_approach_odometry():
            raise RuntimeError('Short straight sensing or clearance gate failed')
        return distance

    def approach(self, goal, *, short_straight=False, crossing_fast=False):
        distance = (self.prepare_short_straight(distance_m=.30 if crossing_fast else .25)
                    if short_straight or crossing_fast else self.prepare_approach(goal))
        speed = self.SHORT_STRAIGHT_SPEED_MPS if short_straight or crossing_fast else .05
        self.arm_motion()
        self.report['motion_requested'] = True
        started = time.monotonic()
        initial = self.pose
        if short_straight:
            self.report['short_straight']['initial_odom'] = initial
        c, s = math.cos(initial[2]), math.sin(initial[2])
        trace = self.report.setdefault('approach_trajectory', [])
        while time.monotonic() - started < 15.:
            self.check()
            if not self.fresh_approach_odometry():
                raise RuntimeError('Wheel or filtered odometry became stale during approach')
            if self.turn_blocked:
                self.capture_clearance_abort()
                raise RuntimeError('Turn clearance or lidar coverage lost during approach')
            if self.forward_blocked:
                return 'obstacle'
            if math.dist(initial[:2], self.pose[:2]) >= min(distance, .40):
                if short_straight:
                    return 'distance'
                raise RuntimeError('Approach travel limit reached before obstacle detection')
            x, y, yaw = self.pose
            heading_error = math.remainder(initial[2] - yaw, math.tau)
            if abs(heading_error) > .20:
                raise RuntimeError('Approach heading left the trial envelope')
            lateral = -(x - initial[0]) * s + (y - initial[1]) * c
            if (short_straight or crossing_fast) and abs(lateral) > .03:
                raise RuntimeError('Short straight lateral tracking bound exceeded')
            # Same lookahead, proportional gain and turn cap as SquareRun.drive_edge.
            error = math.remainder(heading_error - math.atan2(lateral, .45), math.tau)
            turn = max(-.20, min(.20, 1.2 * error))
            trace.append(dict(stamp_ns=self.get_clock().now().nanoseconds,
                              elapsed_s=time.monotonic() - started, odom_xy_yaw=self.pose,
                              heading_error_rad=heading_error, lateral_error_m=lateral,
                              command_vx_wz=(speed, turn), wheel_vx_wz=self.wheel_twist))
            self.command(speed, turn)
        raise RuntimeError('Approach timeout')

    def stop_and_isolate(self):
        stop = {}
        self.stop_motion(stop)
        if self.goal_request is not None and self.active_handle is None:
            self.active_handle = self.await_result(self.goal_request, 3.)
            if self.active_handle.accepted:
                self.active_result = self.active_handle.get_result_async()
        if self.active_handle is not None and self.active_result is not None and not self.active_result.done():
            response = self.await_result(self.active_handle.cancel_goal_async(), 2.)
            if not response.goals_canceling and not self.active_result.done():
                raise RuntimeError('Controller cancellation was not accepted')
            self.await_result(self.active_result, 3.)
        self.goal_request = None
        self.active_handle = self.active_result = None
        self.last_stop_stamp_ns = self.get_clock().now().nanoseconds
        if 'short_straight' in self.report:
            trial = self.report['short_straight']
            trial['stopped_odom'] = self.pose
            if 'initial_odom' in trial:
                trial['stopped_displacement_m'] = math.dist(trial['initial_odom'][:2], self.pose[:2])
        gate = self.gate()
        return {'zero_encoder': self.wheel_zero_streak >= 8,
                'permit_expired': (gate.get('mcu') or {}).get('state') == 2,
                'disabled': gate.get('state') == 'DISABLED' and not gate.get('enabled'),
                'command_source_isolated': self.motion_isolated}

    def capture_post_stop_obstacle(self, *, forward_limit=.35):
        if self.last_stop_stamp_ns is None:
            raise RuntimeError('Stop confirmation is required before scanning')

        def ready():
            if self.current_scan is None:
                return False
            stamp = Time.from_msg(self.current_scan.header.stamp)
            return (stamp.nanoseconds > self.last_stop_stamp_ns
                    and self.buffer.can_transform('map', 'laser_link', stamp))

        if not self.spin_until(ready, 3.):
            raise RuntimeError('No new scan with matching map transform after stop')
        scan = self.current_scan
        stamp = Time.from_msg(scan.header.stamp)
        transform = self.buffer.lookup_transform('map', 'laser_link', stamp).transform
        from check_localization import yaw
        heading = yaw(transform.rotation)
        points = []
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            if (math.isfinite(distance) and scan.range_min <= distance < scan.range_max
                    and math.cos(angle) > 0 and abs(distance * math.sin(angle)) < self.forward_half_width_m
                    and .035 + distance * math.cos(angle) < forward_limit):
                direction = heading + angle
                points.append((transform.translation.x + distance * math.cos(direction),
                               transform.translation.y + distance * math.sin(direction)))
        if not points:
            raise RuntimeError('No post-stop obstacle return in the forward corridor')
        self.report['obstacle_scan'] = dict(stamp_ns=stamp.nanoseconds,
            stop_stamp_ns=self.last_stop_stamp_ns, tf_stamp_ns=Time.from_msg(
                self.buffer.lookup_transform('map', 'laser_link', stamp).header.stamp).nanoseconds,
            hit_count=len(points))
        return {'scan_stamp_ns': stamp.nanoseconds, 'hit_points': points}

    def verify_parked_goal(self, goal):
        from check_localization import yaw

        pose = None

        def fresh_pose():
            nonlocal pose
            if not self.buffer.can_transform('map', 'base_link', Time()):
                return False
            transform = self.buffer.lookup_transform('map', 'base_link', Time())
            if Time.from_msg(transform.header.stamp).nanoseconds <= self.last_stop_stamp_ns:
                return False
            pose = transform.transform
            return True

        if not self.spin_until(fresh_pose, 2.):
            raise RuntimeError('No fresh map pose after final stop')
        position_error = math.dist((pose.translation.x, pose.translation.y),
                                   (goal.pose.position.x, goal.pose.position.y))
        yaw_error = abs(math.remainder(yaw(pose.rotation) - yaw(goal.pose.orientation), math.tau))
        result = {'position_error_m': position_error, 'yaw_error_rad': yaw_error}
        self.report['parked_goal'] = result
        # Match the configured short_goal tolerances, measured against the requested pose.
        if not (position_error <= .035 and yaw_error <= .30):
            raise RuntimeError('Parked pose is outside the requested goal tolerances')
        return result

    def replan(self, goal, observation, *, planner_id='GridBased', split_inflation=False,
               exact_goal=False, via=None, comparison=None, snapshot_only=False,
               tracking_margin_m=TRACKING_OFFSET_LIMIT_M, allow_observed_contact=False):
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            self.check_cancel()
            try:
                path, report = self.replanner.request(
                    goal, stop_confirmed=self.motion_isolated,
                    last_scan_at=lambda: self.scan_at, obstacle_observation=observation,
                    planner_id=planner_id, split_inflation=split_inflation, exact_goal=exact_goal,
                    obstacle_checks=self.report.setdefault('obstacle_costmap_checks', []), via=via,
                    comparison=comparison, snapshot_only=snapshot_only,
                    tracking_margin_m=tracking_margin_m, allow_observed_contact=allow_observed_contact)
                break
            except RuntimeError as error:
                if str(error) not in ('Global costmap is older than the post-stop scan',
                                      'Post-stop obstacle absent from global costmap'):
                    raise
                self.spin_until(lambda: False, .10)
        else:
            raise RuntimeError('Post-stop obstacle did not reach the global costmap')
        if snapshot_only:
            return path, report
        self.path_digest = path_digest(path)
        report.update(map_fresh=True, scan_fresh=True, tf_fresh=True,
                      path_valid=True, goal_matches=True)
        return path, report

    def plan_frozen_starts(self, goal, observation, comparison):
        from check_localization import yaw

        self.replan(goal, observation, comparison=comparison, snapshot_only=True)
        p = goal.pose.position
        comparison['goal'] = [p.x, p.y, yaw(goal.pose.orientation)]
        directory = self.output / 'frozen-planning'
        directory.mkdir(exist_ok=False)
        (directory / 'snapshot.json').write_text(json.dumps(comparison))
        source = Path(__file__).resolve().parent
        if os.getenv('ROS_DOMAIN_ID', '0') == '216':
            raise RuntimeError('Frozen planner domain must differ from the vehicle domain')
        env = dict(os.environ, ROS_DOMAIN_ID='216', ROS_LOCALHOST_ONLY='1')
        with (directory / 'worker.log').open('w') as log:
            with subprocess.Popen([sys.executable, str(source / 'plan_frozen_starts.py'),
                                   str(directory), str(source / 'continuous_planner.yaml')],
                                  env=env, stdout=log, stderr=subprocess.STDOUT) as worker:
                try:
                    if not self.spin_until(lambda: worker.poll() is not None, 50.):
                        raise RuntimeError('Frozen planner worker timed out')
                    self.check_cancel()
                    if worker.returncode:
                        raise RuntimeError('Frozen planner worker failed; see worker.log')
                finally:
                    if worker.poll() is None:
                        worker.terminate()
        return json.loads((directory / 'result.json').read_text())

    def fresh_approach_odometry(self):
        now = time.monotonic()
        return (now - self.odom_at <= .20 and now - self.wheel_at <= .20
                and now - self.ekf_wheel_input_at <= .20
                and self.count_publishers('/stage1/odom_candidate') == 1
                and self.count_subscribers('/stage1/odom_candidate') >= 2)

    def prepare_early_bypass(self, goal, *, via=None, max_path_m=.85):
        if not self.spin_until(self.fresh_approach_odometry, 4.):
            raise RuntimeError('Fresh wheel, EKF wheel input or filtered odometry unavailable')
        self.prepare()
        self.spin_until(lambda: self.wheel_zero_streak >= 8, 1.)
        gate = self.gate()
        if gate.get('state') != 'DISABLED' or gate.get('enabled') or self.wheel_zero_streak < 8:
            raise RuntimeError('Early planning requires disabled motion and consecutive zero encoders')
        now = self.get_clock().now().nanoseconds
        self.last_stop_stamp_ns = now
        self.motion_isolated = True
        observation = self.capture_post_stop_obstacle(forward_limit=.65)
        path, report = self.replan(goal, observation, planner_id='Hybrid15',
                                   split_inflation=True, exact_goal=True, via=via)
        start = self.map_pose()
        points = report['path_points']
        distance = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        start_offset = distance_to_path(start[:2], points)
        self.report['early_path_envelope'] = dict(
            path_length_m=distance, start_offset_m=start_offset, start_map_xy_yaw=start,
            path_length_ok=.45 <= distance <= max_path_m,
            max_path_m=max_path_m,
            start_offset_ok=start_offset <= TRACKING_OFFSET_LIMIT_M)
        if not .45 <= distance <= max_path_m or start_offset > TRACKING_OFFSET_LIMIT_M:
            raise RuntimeError('Early path is outside the bounded trial envelope')
        return path, report

    def plan_alignment(self, goal, observation):
        return self.replan(goal, observation, split_inflation=True)

    def replan_after_alignment(self, goal, observation):
        clearance = self.check_post_turn_clearance()
        if not all(clearance.values()) or not self.motion_isolated:
            raise RuntimeError('No fresh clearance from the aligned stopped pose')
        path, report = self.replan(goal, observation, planner_id='Hybrid15',
                                   split_inflation=True)
        if self.forward_blocked or self.turn_blocked:
            raise RuntimeError('Clearance lost during aligned planning')
        return path, report

    def align_to_path(self, path, *, lookahead=.24):
        if path_digest(path) != self.path_digest:
            raise RuntimeError('Replanned path changed before alignment')
        start = self.map_pose()
        target = next((p.pose.position for p in path.poses
                       if math.dist(start[:2], (p.pose.position.x, p.pose.position.y)) >= lookahead), None)
        if target is None:
            raise RuntimeError('Path lacks a usable alignment point')
        heading = math.atan2(target.y - start[1], target.x - start[0])
        delta = math.remainder(heading - start[2], math.tau)
        if not -math.pi < delta < 0 or self.turn_blocked:
            raise RuntimeError('Only a clear right alignment is supported')
        initial = self.pose
        self.arm_motion()
        self.turn_right(initial[2] + delta, .35, {}, braking_mode='turn-predictive')

    def check_post_turn_clearance(self):
        stamps = set()

        def clear_scans():
            scan = self.current_scan
            if scan is not None:
                stamp = Time.from_msg(scan.header.stamp).nanoseconds
                if stamp > self.last_stop_stamp_ns and not self.forward_blocked and not self.turn_blocked:
                    stamps.add(stamp)
                elif stamp > self.last_stop_stamp_ns:
                    stamps.clear()
            return len(stamps) >= 3

        fresh = self.spin_until(clear_scans, 2.)
        return {'fresh_after_stop': fresh and time.monotonic() - self.scan_at <= .35,
                'forward_clear': not self.forward_blocked, 'turn_clear': not self.turn_blocked,
                'tf_fresh': self.buffer.can_transform('map', 'laser_link', self.scan_stamp)}

    def prepare_bypass_tracking(self, omni_stop_m=.15):
        if not self.motion_isolated or self.wheel_zero_streak < 8:
            raise RuntimeError('Bypass requires confirmed stop')
        if omni_stop_m not in (.15, .20):
            raise RuntimeError('Bypass omni stop must be 0.15 or 0.20 m')
        previous_scan = self.scan_at
        self.forward_stop_m = .20
        self.turn_stop_m = omni_stop_m
        if not self.spin_until(lambda: self.scan_at > previous_scan, 2.):
            raise RuntimeError('No fresh scan after switching to bypass protection')
        self.check(actuating=False)
        if self.forward_blocked or self.turn_blocked or time.monotonic() - self.scan_at > .35:
            raise RuntimeError('Bypass start is blocked or scan is stale')
        self.report['bypass_forward_stop_m'] = self.forward_stop_m
        self.report['bypass_turn_stop_m'] = self.turn_stop_m

    def capture_clearance_abort(self):
        scan = self.current_scan
        rows = []
        if scan is not None:
            for index, distance in enumerate(scan.ranges):
                if not math.isfinite(distance) or not scan.range_min <= distance < scan.range_max:
                    continue
                angle = scan.angle_min + index * scan.angle_increment
                rows.append((distance, angle, .035 + distance * math.cos(angle),
                             distance * math.sin(angle)))
            rows.sort(key=lambda row: row[0])
        self.report['clearance_abort'] = {
            'forward_blocked': self.forward_blocked,
            'turn_blocked': self.turn_blocked,
            'scan_stamp_ns': (Time.from_msg(scan.header.stamp).nanoseconds
                              if scan is not None else None),
            'nearest': [[round(row[0], 4), round(math.degrees(row[1]), 2),
                         round(row[2], 4), round(row[3], 4)] for row in rows[:10]],
            'valid_returns': len(rows),
            'forward_stop_m': self.forward_stop_m,
            'turn_stop_m': self.turn_stop_m,
            'forward_half_width_m': self.forward_half_width_m,
        }

    def follow_path(self, path, *, early_trial=False, long_arc=False, bypass_trial=False):
        if path_digest(path) != self.path_digest:
            raise RuntimeError('Replanned path changed before tracking')
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if self.forward_blocked or self.turn_blocked or time.monotonic() - self.scan_at > .35:
            raise RuntimeError('Clearance lost before tracking started')
        if early_trial or bypass_trial:
            self.check(actuating=False)
            if self.wheel_zero_streak < 8:
                raise RuntimeError('Standstill lost before early tracking')
            self.report['motion_requested'] = True
        self.arm_motion()
        goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='short_goal')
        self.goal_request = self.track_client.send_goal_async(goal)
        self.active_handle = self.await_result(self.goal_request, 2.)
        if not self.active_handle.accepted:
            raise RuntimeError('FollowPath goal rejected')
        self.active_result = self.active_handle.get_result_async()
        started = time.monotonic()
        last_xy = self.pose[:2]
        travelled = 0.
        forwarded = False
        timeout = 90. if bypass_trial else (self.LONG_ARC_TIMEOUT_S if long_arc else (25. if early_trial else 60.))
        travel_limit = 2.6 if bypass_trial else (self.LONG_ARC_TRAVEL_M if long_arc else .85)
        if early_trial or bypass_trial:
            self.report['tracking_limits'] = dict(timeout_s=timeout, travel_limit_m=travel_limit)
        while not self.active_result.done() and time.monotonic() - started < timeout:
            self.check()
            if early_trial or bypass_trial:
                xy = self.pose[:2]
                travelled += math.dist(last_xy, xy)
                last_xy = xy
                if travelled > travel_limit:
                    raise RuntimeError('Early trial exceeded its odometry travel limit')
            if self.count_publishers(INPUT_TOPIC) != 1:
                raise RuntimeError('FollowPath command source is not unique')
            if self.forward_blocked or self.turn_blocked:
                self.capture_clearance_abort()
                raise RuntimeError('Lidar clearance lost during path tracking')
            if early_trial or bypass_trial:
                from check_localization import yaw

                map_tf = self.buffer.lookup_transform('map', 'base_link', Time())
                stamp = Time.from_msg(map_tf.header.stamp)
                odom_tf = self.buffer.lookup_transform('odom', 'base_link', stamp)
                map_pose = (map_tf.transform.translation.x, map_tf.transform.translation.y,
                            yaw(map_tf.transform.rotation))
                synced_odom = (odom_tf.transform.translation.x, odom_tf.transform.translation.y,
                               yaw(odom_tf.transform.rotation))
            else:
                map_pose = self.map_pose()
            offset = distance_to_path(map_pose[:2], points)
            if early_trial or bypass_trial:
                row = dict(elapsed_s=time.monotonic() - started,
                           stamp_ns=self.get_clock().now().nanoseconds,
                           pose_stamp_ns=stamp.nanoseconds, map_xy_yaw=map_pose,
                           odom_xy_yaw=synced_odom, offset_m=offset)
                self.report['trajectory'].append(row)
            if not bypass_trial and offset > TRACKING_OFFSET_LIMIT_M:
                raise RuntimeError('Vehicle left the validated path corridor')
            if self.command_at < started or time.monotonic() - self.command_at > .15:
                if time.monotonic() - started > .7:
                    raise RuntimeError('Controller command became stale')
                self.command()
                if early_trial or bypass_trial:
                    row['forwarded_vx_wz'] = (0., 0.)
                continue
            twist = self.latest_command
            vx, wz = twist.linear.x, twist.angular.z
            if (not math.isfinite(vx) or not math.isfinite(wz) or not 0 <= vx <= .10 + 1e-6
                    or any((twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y))):
                raise RuntimeError('Unexpected controller velocity')
            # Scale both components together so output limiting preserves curvature.
            linear_limit = .08 if bypass_trial else .05
            scale = min(1., linear_limit / vx if vx else 1., .35 / abs(wz) if wz else 1.)
            if early_trial or bypass_trial:
                row['controller_vx_wz'] = (vx, wz)
            if (early_trial or bypass_trial) and not forwarded:
                if vx <= .001 and abs(wz) > .01:
                    raise RuntimeError('Early trial would start with an in-place turn')
                forwarded = vx > .001
            self.command(vx * scale, wz * scale)
            if early_trial or bypass_trial:
                row['forwarded_vx_wz'] = (vx * scale, wz * scale)
        if not self.active_result.done():
            raise RuntimeError('FollowPath timed out')
        result = self.active_result.result()
        self.report['follow_status'] = result.status
        return {'goal_matches': path_digest(path) == self.path_digest,
                'controller_succeeded': (result.status == GoalStatus.STATUS_SUCCEEDED
                                         and (not (early_trial or bypass_trial) or forwarded))}
