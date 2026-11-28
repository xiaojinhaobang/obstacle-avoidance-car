"""Check curved FollowPath tracking and cancellation with a synthetic robot."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def rotate(quaternion, yaw):
    quaternion.z = math.sin(yaw / 2)
    quaternion.w = math.cos(yaw / 2)


def legacy_velocity_limits(msg):
    # Match the velocity checks and clipping in stage3/follow_path.py.
    linear, angular = msg.linear.x, msg.angular.z
    if (not math.isfinite(linear) or not math.isfinite(angular)
            or not 0. <= linear <= .10 + 1e-6
            or any((msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y))):
        raise RuntimeError('unexpected controller velocity')
    return min(linear, .10), max(-.35, min(angular, .35))


class RecordedMap:
    def __init__(self, path):
        import numpy as np

        self.np = np
        with np.load(path) as data:
            self.grid, self.origin = data['grid'], data['origin']
            self.resolution = float(data['resolution'])
            self.board = data['board']
        rows, cols = np.where(self.grid != 0)
        self.nonfree = self.origin + (np.column_stack([cols, rows]) + .5) * self.resolution
        self.steps = np.arange(.04, 4., .015)

    def scan(self, x, y, yaw, angle_min, angle_increment):
        np = self.np
        angles = yaw + angle_min + np.arange(720) * angle_increment
        cols = np.floor((x + np.cos(angles[:, None]) * self.steps - self.origin[0])
                        / self.resolution).astype(int)
        rows = np.floor((y + np.sin(angles[:, None]) * self.steps - self.origin[1])
                        / self.resolution).astype(int)
        height, width = self.grid.shape
        valid = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        hits = valid & (self.grid[rows.clip(0, height - 1), cols.clip(0, width - 1)] == 100)
        return np.where(hits.any(axis=1), self.steps[hits.argmax(axis=1)], np.inf).tolist()

    def clearance(self, trace, radius, max_step):
        np = self.np
        points = np.unique(np.asarray(trace)[:, :2], axis=0)

        def bound(cells):
            distances = (np.linalg.norm(np.maximum(abs(cells - p) - self.resolution / 2, 0),
                                        axis=1).min() for p in points)
            return float(min(distances) - radius - max_step / 2)

        return dict(map_nonfree_clearance_lower_bound_m=bound(self.nonfree),
                    map_board_clearance_lower_bound_m=bound(self.board))


def run(node, points, finish, initial_yaw_deg, obstacle_y, cancel_at_x, inject_obstacle,
        lidar_guard, drop_scan, drop_commands, recorded_map=None, start=None,
        limit_velocity=False, staged_start=False, stage_scan_fault=None, lookahead=.24,
        align_tangent=False, trace_lookahead=False, slow_zone=None, scale_turn=False,
        path_yaws=None, preserve_curvature=False, replan_at_pose=None,
        aligned_planner='Hybrid15'):
    commands = []
    raw_commands = []
    turn_stop_stamp = None
    stage_fault_until = 0.
    stage_report = None
    slowed_commands = 0

    def receive_velocity(msg):
        nonlocal slowed_commands
        received = time.monotonic()
        linear, angular = msg.linear.x, msg.angular.z
        if limit_velocity:
            raw_commands.append((received, linear, angular))
            limited_linear, limited_angular = legacy_velocity_limits(msg)
            if preserve_curvature:
                scale = min(1., .05 / linear if linear else 1.,
                            .35 / abs(angular) if angular else 1.)
                linear, angular = linear * scale, angular * scale
            else:
                linear, angular = limited_linear, limited_angular
        if slow_zone:
            y_min, y_max, speed = slow_zone
            if y_min <= y <= y_max and linear > speed:
                if scale_turn:
                    angular *= speed / linear
                linear = speed
                slowed_commands += 1
        commands.append((received, linear, angular))

    guarded_topic = '/bypass_sim/guarded_cmd_vel'
    output_topic = guarded_topic if lidar_guard else '/bypass_sim/cmd_vel'
    velocity = node.create_subscription(Twist, '/bypass_sim/cmd_vel', receive_velocity, 20)
    guard = None
    if lidar_guard:
        class Guard:
            forward_blocked = turn_blocked = True
            scan_at = 0.
            command_at = None
            last_nonzero = None
            tripped_at = None
            trip_reason = None
            trip_source = None
            raw_after_trip = 0
            raw_after_recovery = 0
            turn_only = staged_start
            clear_after_turn = []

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
                    self.forward_blocked |= 0 <= x < .28 and abs(y) < .13
                    self.turn_blocked |= x * x + y * y < .20 ** 2
                self.forward_blocked |= ahead < 12
                self.turn_blocked |= valid_returns < 50
                self.scan_at = time.monotonic()

            def scan(self, msg):
                received = time.monotonic()
                self.on_scan(msg)
                if self.turn_blocked or (self.forward_blocked and not self.turn_only):
                    self.trip(received, 'clearance', 'scan')
                if self.turn_only and turn_stop_stamp is not None and msg.header.frame_id == 'laser_link':
                    stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                    if stamp > turn_stop_stamp:
                        if self.forward_blocked or self.turn_blocked:
                            self.clear_after_turn.clear()
                        elif not self.clear_after_turn or stamp > self.clear_after_turn[-1]:
                            self.clear_after_turn.append(stamp)

            def trip(self, received, reason, source):
                if self.tripped_at is None:
                    self.tripped_at = received
                    self.trip_reason = reason
                    self.trip_source = source
                    guarded_pub.publish(Twist())

            def check_timeouts(self, source):
                now = time.monotonic()
                if now - self.scan_at > .15:
                    self.trip(now, 'scan_timeout', source)
                elif self.command_at is not None and now - self.command_at > .20:
                    self.trip(now, 'command_timeout', source)

            def command(self, msg):
                self.check_timeouts('command')
                self.command_at = time.monotonic()
                if self.tripped_at is not None or self.turn_only:
                    if msg.linear.x or msg.angular.z:
                        self.raw_after_trip += 1
                        if drop_ended_at is not None and self.scan_at >= drop_ended_at:
                            self.raw_after_recovery += 1
                    msg = Twist()
                elif msg.linear.x or msg.angular.z:
                    self.last_nonzero = msg
                guarded_pub.publish(msg)

        def deliver_command(msg):
            nonlocal muted_commands
            if drop_commands and drop_started_at is not None and drop_ended_at is None:
                muted_commands += 1
                return
            guard.command(msg)

        node.destroy_subscription(velocity)
        guard = Guard()
        guarded_pub = node.create_publisher(Twist, guarded_topic, 10)
        node.create_subscription(Twist, '/bypass_sim/cmd_vel', deliver_command, 20)
        node.create_subscription(LaserScan, '/scan', guard.scan, 10)
        velocity = node.create_subscription(Twist, output_topic, receive_velocity, 20)
    odom_pub = node.create_publisher(Odometry, '/odometry/filtered', 10)
    scan_pub = node.create_publisher(LaserScan, '/scan', 10)
    tf = TransformBroadcaster(node)
    lifecycle = node.create_client(ChangeState, '/controller_server/change_state')
    costs = node.create_client(GetCostmap, '/local_costmap/get_costmap')
    action = ActionClient(node, FollowPath, '/follow_path')
    start = start or points[0]
    x, y = start
    yaw = math.radians(initial_yaw_deg)
    last = time.monotonic()
    trace = []
    lookahead_samples = []
    timed_poses = []
    if trace_lookahead:
        def receive_lookahead(msg):
            lookahead_samples.append((time.monotonic(), msg.header.frame_id,
                                      msg.point.x, msg.point.y, msg.point.z))

        node.create_subscription(PointStamped, '/lookahead_point', receive_lookahead, 20)
    injection = None
    drop_started_at = drop_ended_at = None
    last_scan_before_drop = None
    last_command_before_drop = None
    muted_commands = 0
    replayed_nonzero = None

    def tick():
        nonlocal x, y, yaw, last, injection, drop_started_at, drop_ended_at
        nonlocal last_scan_before_drop
        nonlocal last_command_before_drop, replayed_nonzero
        now = time.monotonic()
        dt = now - last
        last = now
        linear, angular = (0., 0.)
        if commands and now - commands[-1][0] < .25:
            _, linear, angular = commands[-1]
        x += linear * dt * math.cos(yaw + angular * dt / 2)
        y += linear * dt * math.sin(yaw + angular * dt / 2)
        yaw += angular * dt
        trace.append([x, y, yaw])
        if trace_lookahead:
            timed_poses.append((now, x, y, yaw, linear, angular))
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id, odom.header.stamp = 'odom', stamp
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        rotate(odom.pose.pose.orientation, yaw)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = linear, angular
        transforms = []
        for parent, child, px, py, angle in (
            ('map', 'odom', 0., 0., 0.), ('odom', 'base_link', x, y, yaw),
            ('base_link', 'laser_link', .035 if lidar_guard or recorded_map else 0., 0., 0.),
        ):
            transform = TransformStamped()
            transform.header.frame_id, transform.header.stamp = parent, stamp
            transform.child_frame_id = child
            transform.transform.translation.x, transform.transform.translation.y = px, py
            rotate(transform.transform.rotation, angle)
            transforms.append(transform)
        tf.sendTransform(transforms)
        odom_pub.publish(odom)
        if (drop_scan or drop_commands) and drop_started_at is None and x >= .30 and linear > .001:
            drop_started_at = time.monotonic()
            last_scan_before_drop = guard.scan_at
            last_command_before_drop = guard.command_at
        if drop_started_at is not None and drop_ended_at is None:
            if now - drop_started_at < .65:
                if drop_scan:
                    return
            else:
                drop_ended_at = time.monotonic()
                if drop_commands and not drop_scan:
                    delayed = guard.last_nonzero
                    assert delayed is not None and guard.tripped_at is not None
                    replayed_nonzero = [delayed.linear.x, delayed.angular.z]
                    deliver_command(delayed)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'laser_link', stamp
        scan.angle_min, scan.angle_increment = -math.pi, math.tau / 720
        scan.angle_max = scan.angle_min + 719 * scan.angle_increment
        scan.range_min, scan.range_max = .04, 4.
        if inject_obstacle and injection is None and x >= .95 and linear > .001:
            injection = (time.monotonic(), x + .18, y, x)
        barriers = [(1., obstacle_y)]
        if injection is not None:
            barriers.append(injection[1:3])
        offset = .035 if lidar_guard or recorded_map else 0.
        sensor_x, sensor_y = x + offset * math.cos(yaw), y + offset * math.sin(yaw)
        if recorded_map:
            if now < stage_fault_until and stage_scan_fault == 'stale':
                return
            ranges = recorded_map.scan(sensor_x, sensor_y, yaw, scan.angle_min,
                                       scan.angle_increment)
            if now < stage_fault_until and stage_scan_fault == 'blocked':
                ranges[355:366] = [.21] * 11
            scan.ranges = ranges
            scan_pub.publish(scan)
            return
        for i in range(720):
            angle = scan.angle_min + i * scan.angle_increment + yaw
            cosine = math.cos(angle)
            sine = math.sin(angle)
            nearest = math.inf
            if lidar_guard:
                wall_x = 3. if cosine > 0 else -1.
                wall_y = 1.5 if sine > 0 else -1.5
                nearest = min((wall_x - sensor_x) / cosine if abs(cosine) > 1e-6 else math.inf,
                              (wall_y - sensor_y) / sine if abs(sine) > 1e-6 else math.inf)
            if abs(cosine) > 1e-6:
                for barrier_x, barrier_y in barriers:
                    distance = (barrier_x - sensor_x) / cosine
                    if .04 <= distance < 4. and abs(sensor_y + distance * sine - barrier_y) <= .25:
                        nearest = min(nearest, distance)
            scan.ranges.append(nearest)
        scan_pub.publish(scan)

    def wait(predicate, seconds=8.):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=.05)
        raise RuntimeError('Timed out waiting for ' + predicate.__name__)

    def result(future):
        wait(future.done)
        return future.result()

    timer = node.create_timer(.025, tick)
    wait(lifecycle.service_is_ready)
    for transition in (1, 3):
        request = ChangeState.Request()
        request.transition.id = transition
        assert result(lifecycle.call_async(request)).success
    wait(action.server_is_ready)
    wait(costs.service_is_ready)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        marked = result(costs.call_async(GetCostmap.Request())).map.data.count(254)
        if marked:
            break
    assert marked, 'Synthetic obstacle never marked'
    if guard:
        wait(lambda: guard.scan_at > 0.)
        assert guard.tripped_at is None, 'Guard rejected clear initial scan'

    if staged_start:
        assert guard.forward_blocked and not guard.turn_blocked, 'Expected forward blocked and turn clear at start'
        alignment_plan = None
        aligned_plan = None
        if replan_at_pose:
            guarded_pub.publish(Twist())
            wait(lambda: bool(commands) and commands[-1][1:] == (0., 0.))
            alignment_plan = replan_at_pose('GridBased', (x, y, yaw), wait)
            if not alignment_plan['split_check_pass']:
                guard.trip(time.monotonic(), 'alignment_path_rejected', 'alignment_plan')
            planned_at = time.monotonic()
            wait(lambda: guard.scan_at > planned_at, seconds=1.)
            guard.check_timeouts('alignment_plan')
            points = alignment_plan['path_points']
        # Estimate the initial path direction at the same radius used by RPP.
        if guard.tripped_at is not None:
            heading = yaw
        elif align_tangent:
            first = points[0]
            second = next(point for point in points[1:] if math.dist(first, point) >= .02)
            heading = math.atan2(second[1] - first[1], second[0] - first[0])
        else:
            look = next(point for point in points if math.dist(start, point) >= lookahead)
            heading = math.atan2(look[1] - y, look[0] - x)
        begin_yaw = yaw
        stage_begin = time.monotonic()
        while time.monotonic() - stage_begin < 12. and guard.tripped_at is None:
            guard.check_timeouts('prealign')
            error = math.remainder(heading - yaw, math.tau)
            if abs(error) <= .05 or guard.tripped_at is not None:
                break
            turn = Twist()
            turn.angular.z = max(-.35, min(.35, 1.2 * error))
            guarded_pub.publish(turn)
            rclpy.spin_once(node, timeout_sec=.02)
        if guard.tripped_at is None and abs(math.remainder(heading - yaw, math.tau)) > .05:
            guard.trip(time.monotonic(), 'prealign_timeout', 'prealign')
        before_stop = len(commands)
        guarded_pub.publish(Twist())
        wait(lambda: len(commands) > before_stop and commands[-1][1:] == (0., 0.))
        stopped_index = len(commands) - 1
        turn_stop_stamp = node.get_clock().now().nanoseconds
        if stage_scan_fault:
            stage_fault_until = time.monotonic() + (.45 if stage_scan_fault == 'stale' else 1.25)
        deadline = time.monotonic() + 1.
        while (len(guard.clear_after_turn) < 3 and guard.tripped_at is None
               and time.monotonic() < deadline):
            guard.check_timeouts('post_turn')
            rclpy.spin_once(node, timeout_sec=.02)
        if len(guard.clear_after_turn) < 3:
            guard.trip(time.monotonic(), 'forward_clearance_after_turn', 'post_turn')
        guard.check_timeouts('post_turn')
        if replan_at_pose and guard.tripped_at is None:
            aligned_plan = replan_at_pose(aligned_planner, (x, y, yaw), wait)
            if not aligned_plan['split_check_pass']:
                guard.trip(time.monotonic(), 'aligned_path_rejected', 'aligned_plan')
            planned_at = time.monotonic()
            wait(lambda: guard.scan_at > planned_at, seconds=1.)
            guard.check_timeouts('aligned_plan')
            if guard.forward_blocked or guard.turn_blocked:
                guard.trip(time.monotonic(), 'forward_clearance_after_plan', 'aligned_plan')
            points = aligned_plan['path_points']
            path_yaws = aligned_plan['path_yaws_rad']
        stage_report = dict(
            initial_forward_blocked=True,
            turn_deg=math.degrees(math.remainder(yaw - begin_yaw, math.tau)),
            displacement_m=math.dist(start, (x, y)),
            turn_only_commands=len(commands),
            post_turn_clear_scan_stamps_ns=guard.clear_after_turn[:3],
            turn_stop_stamp_ns=turn_stop_stamp,
            injected_scan_fault=stage_scan_fault,
            follow_goal_sent=False,
        )
        if replan_at_pose:
            stage_report.update(initial_plan=alignment_plan, aligned_plan=aligned_plan)
        assert all(v == 0 for _, v, _ in commands) and stage_report['displacement_m'] == 0.
        if guard.tripped_at is not None:
            end = time.monotonic() + 1.
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
            assert all(v == w == 0 for _, v, w in commands[stopped_index:])
            stage_report['clear_scans_observed_after_abort'] = len(guard.clear_after_turn)
            stage_report['post_abort_zero_observation_s'] = time.monotonic() - end + 1.
            return dict(status='NOT_STARTED', guard_trip_reason=guard.trip_reason,
                        guard_trip_source=guard.trip_source, stage_start=stage_report,
                        trace=trace, commands=[[t-stage_begin, v, w] for t, v, w in commands])
        guard.turn_only = False

    goal = FollowPath.Goal()
    goal.controller_id, goal.goal_checker_id = 'FollowPath', 'short_goal'
    path = RosPath()
    path.header.frame_id = 'map'
    path.header.stamp = node.get_clock().now().to_msg()
    for index, (px, py) in enumerate(points):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x, pose.pose.position.y = px, py
        if path_yaws is None:
            nx, ny = points[min(index + 1, len(points) - 1)]
            heading = math.atan2(ny - py, nx - px)
        else:
            heading = path_yaws[index]
        rotate(pose.pose.orientation, heading)
        path.poses.append(pose)
    goal.path = path
    assert node.count_subscribers('/bypass_sim/cmd_vel') == 1
    if guard:
        watchdog = node.create_timer(.02, lambda: guard.check_timeouts('timer'))
    handle = result(action.send_goal_async(goal))
    assert handle.accepted
    if stage_report is not None:
        stage_report['follow_goal_sent'] = True
    outcome = handle.get_result_async()

    def steering():
        assert not outcome.done(), 'Controller terminated before reaching cancellation checkpoint'
        if cancel_at_x is not None:
            return x >= cancel_at_x and commands and commands[-1][1] > .001
        return math.dist(points[0], (x, y)) > .10 and any(
            linear > .001 and abs(angular) > .01 for _, linear, angular in commands)

    if finish:
        reference_time = time.monotonic()
        wait(outcome.done, seconds=65.)
        after = max((i + 1 for i, (_, v, w) in enumerate(commands) if v or w), default=0)
        if inject_obstacle:
            assert injection is not None, 'Route terminated before obstacle injection'
            reference_time = injection[0]
            after = next((i for i, (t, _, _) in enumerate(commands) if t >= reference_time),
                         len(commands))
        if drop_scan or drop_commands:
            assert drop_started_at is not None and drop_ended_at is not None
            reference_time = drop_started_at
            after = next((i for i, (t, _, _) in enumerate(commands) if t >= reference_time),
                         len(commands))
    else:
        wait(steering, seconds=65. if cancel_at_x is not None else 8.)
        after = len(commands)
        cancel_pose = [x, y, yaw]
        reference_time = time.monotonic()
        assert result(handle.cancel_goal_async()).goals_canceling
    status = result(outcome).status
    if guard:
        watchdog.cancel()
    if not finish:
        assert status == GoalStatus.STATUS_CANCELED, status
    wait(lambda: any(linear == angular == 0 for _, linear, angular in commands[after:]))
    stopped = next(i for i in range(after, len(commands))
                   if commands[i][1:] == (0., 0.))
    end = time.monotonic() + 1
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    assert all(linear == angular == 0 for _, linear, angular in commands[stopped:])
    assert node.count_subscribers('/bypass_sim/cmd_vel') == 1
    assert node.count_subscribers(output_topic) == 1
    node.destroy_timer(timer)
    node.destroy_subscription(velocity)
    report = dict(path_points=len(points), marked_cells=marked, status=status,
                initial_yaw_deg=initial_yaw_deg,
                obstacle_y_m=obstacle_y,
                simulated_displacement_m=math.dist(start, (x, y)),
                post_zero_observation_s=time.monotonic() - end + 1,
                trace=trace, commands=[[t - reference_time, v, w] for t, v, w in commands])
    if slow_zone:
        report['slow_zone'] = dict(y_min_m=slow_zone[0], y_max_m=slow_zone[1],
                                   speed_m_s=slow_zone[2], capped_commands=slowed_commands,
                                   scale_turn=scale_turn)
    if trace_lookahead:
        assert lookahead_samples, 'RPP published no received lookahead points'
        report['lookahead_samples'] = [[t - reference_time, *sample]
                                       for t, *sample in lookahead_samples]
        report['timed_sim_poses'] = [[t - reference_time, *sample]
                                     for t, *sample in timed_poses]
    if stage_report is not None:
        report['stage_start'] = stage_report
    if limit_velocity:
        raw_key = 'prelimit_guarded_commands' if lidar_guard else 'raw_controller_commands'
        report[raw_key] = [[t - reference_time, v, w] for t, v, w in raw_commands]
        report.update(
                      clipped_command_count=sum(raw != applied for raw, applied in zip(raw_commands, commands)),
                      peak_applied_linear_m_s=max(abs(v) for _, v, _ in commands),
                      peak_applied_angular_rad_s=max(abs(w) for _, _, w in commands))
    if finish:
        radius = math.hypot(.1125 + .02, .0715 + .02)
        max_step = max(math.dist(a[:2], b[:2]) for a, b in zip(trace, trace[1:]))
        obstacle_distance = min(math.hypot(px - 1., max(abs(py - obstacle_y) - .25, 0.))
                                for px, py, _ in trace)
        boundary_distance = min(min(px + 1., 3. - px, py + 1.5, 1.5 - py)
                                for px, py, _ in trace)
        report.update(
            final_pose=[x, y, yaw],
            goal_position_error_m=math.dist(points[-1], (x, y)),
            goal_yaw_error_rad=abs(math.remainder(yaw, math.tau)),
            obstacle_clearance_lower_bound_m=obstacle_distance - radius - max_step / 2,
            boundary_clearance_lower_bound_m=boundary_distance - radius - max_step / 2,
            padded_radius_m=radius, max_sample_step_m=max_step,
        )
        if replan_at_pose:
            report['requested_goal_error_m'] = math.dist(aligned_plan['goal_xy'], (x, y))
        if recorded_map:
            del report['obstacle_clearance_lower_bound_m'], report['boundary_clearance_lower_bound_m']
            report.update(recorded_map.clearance(trace, radius, max_step))
        if inject_obstacle:
            _, barrier_x, barrier_y, injection_x = injection
            report.update(
                injected_barrier_center_m=[barrier_x, barrier_y],
                robot_x_at_injection_m=injection_x,
                injection_to_zero_ms=1000 * (commands[stopped][0] - reference_time),
                injected_barrier_longitudinal_clearance_lower_bound_m=(
                    barrier_x - max(px for px, _, _ in trace) - radius),
            )
        if guard:
            report.update(
                lidar_guard_tripped=guard.tripped_at is not None,
                raw_nonzero_commands_suppressed=guard.raw_after_trip,
                guard_trip_reason=guard.trip_reason,
                guard_trip_source=guard.trip_source,
            )
            if guard.trip_reason == 'clearance':
                report['guard_scan_callback_to_zero_ms'] = (
                    1000 * (commands[stopped][0] - guard.tripped_at))
        if drop_scan:
            assert guard.trip_reason == 'scan_timeout' or (
                drop_commands and guard.trip_reason == 'command_timeout')
            assert guard.raw_after_recovery > 0
            report.update(
                scan_dropout_duration_ms=1000 * (drop_ended_at - drop_started_at),
                scan_dropout_to_zero_ms=1000 * (commands[stopped][0] - drop_started_at),
                last_scan_to_zero_ms=1000 * (commands[stopped][0] - last_scan_before_drop),
                raw_nonzero_after_scan_recovery_suppressed=guard.raw_after_recovery,
            )
            if drop_commands:
                assert guard.trip_source == 'timer' and muted_commands > 0
                assert commands[stopped][0] < drop_ended_at
                report['muted_nav2_commands'] = muted_commands
        elif drop_commands:
            assert guard.trip_reason == 'command_timeout' and guard.trip_source == 'timer'
            assert commands[stopped][0] < drop_ended_at and replayed_nonzero is not None
            report.update(
                command_dropout_duration_ms=1000 * (drop_ended_at - drop_started_at),
                command_dropout_to_zero_ms=1000 * (commands[stopped][0] - drop_started_at),
                last_command_to_zero_ms=1000 * (commands[stopped][0] - last_command_before_drop),
                muted_nav2_commands=muted_commands,
                delayed_pre_dropout_command=replayed_nonzero,
                nonzero_commands_suppressed_after_recovery=guard.raw_after_recovery,
            )
    else:
        report.update(
            cancel_to_zero_ms=1000 * (commands[stopped][0] - reference_time),
            cancel_pose=cancel_pose, final_pose=[x, y, yaw],
            cancel_to_stop_displacement_m=math.dist(cancel_pose[:2], (x, y)),
        )
    return report


if __name__ == '__main__':
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not os.getenv('ROS_DOMAIN_ID'):
        sys.exit('Requires an isolated localhost ROS domain')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--finish', action='store_true')
    parser.add_argument('--inject-obstacle', action='store_true',
                        help='Add a simulated barrier ahead during a full tracking run')
    parser.add_argument('--cancel-at-x', type=float)
    parser.add_argument('--lidar-guard', action='store_true')
    parser.add_argument('--drop-scan', action='store_true')
    parser.add_argument('--drop-commands', action='store_true')
    parser.add_argument('--recorded-map', type=Path)
    parser.add_argument('--legacy-velocity-limits', action='store_true',
                        help='Apply the stage 3 velocity limits to the simulated recorded-map robot')
    parser.add_argument('--preserve-curvature', action='store_true',
                        help='Use the continuous adapter’s coupled linear and angular limits')
    parser.add_argument('--replan-from-grid', type=Path, metavar='GLOBAL_PLANNER_YAML',
                        help='Plan NavFn and Hybrid15 at the live simulated stop poses')
    parser.add_argument('--aligned-planner', choices=('Hybrid15', 'Hybrid20', 'Hybrid25'))
    parser.add_argument('--exact-goal-endpoint', action='store_true',
                        help='Recheck the aligned path after replacing its final grid-center point')
    parser.add_argument('--staged-start', action='store_true',
                        help='Turn in place before following a recorded route with a blocked start')
    parser.add_argument('--align-tangent', action='store_true', help='Align to the first path segment in staged replay')
    parser.add_argument('--stage-scan-fault', choices=('stale', 'blocked'),
                        help='Inject a fault during the staged post-turn scan check')
    parser.add_argument('--initial-yaw-deg', type=float, default=0.)
    parser.add_argument('--trace-lookahead', action='store_true',
                        help='Record RPP lookahead points and simulated pose on the command timebase')
    parser.add_argument('--slow-zone', nargs=3, type=float, metavar=('Y_MIN', 'Y_MAX', 'SPEED'),
                        help='Cap simulated linear speed inside a recorded-map y interval')
    parser.add_argument('--scale-zone-turn', action='store_true',
                        help='Scale the simulated turn rate by the same factor as linear speed')
    parser.add_argument('config', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.scale_zone_turn and not args.slow_zone:
        parser.error('--scale-zone-turn requires --slow-zone')
    if args.slow_zone:
        lower, upper, speed = args.slow_zone
        if (not args.staged_start or not all(map(math.isfinite, args.slow_zone))
                or lower >= upper or not 0 < speed < .10):
            parser.error('--slow-zone requires --staged-start, ordered finite bounds and 0 < SPEED < 0.10')
    if args.align_tangent and not args.staged_start:
        parser.error('--align-tangent requires --staged-start')
    lookahead = .24
    if args.staged_start:
        import yaml
        controller = yaml.safe_load(args.config.read_text())
        lookahead = float(controller['controller_server']['ros__parameters']['FollowPath']['lookahead_dist'])
    if args.inject_obstacle and not args.finish:
        parser.error('--inject-obstacle requires --finish')
    if args.lidar_guard and not (args.finish or args.cancel_at_x is not None):
        parser.error('--lidar-guard requires --finish or --cancel-at-x')
    if args.drop_scan and (not args.lidar_guard or args.inject_obstacle):
        parser.error('--drop-scan requires --lidar-guard and a single fault per run')
    if args.drop_commands and (not args.lidar_guard or args.inject_obstacle):
        parser.error('--drop-commands requires --lidar-guard and no obstacle injection')
    if args.stage_scan_fault and not args.staged_start:
        parser.error('--stage-scan-fault requires --staged-start')
    if args.staged_start and not (args.recorded_map and args.lidar_guard and args.legacy_velocity_limits):
        parser.error('--staged-start requires --recorded-map, --lidar-guard and --legacy-velocity-limits')
    if args.legacy_velocity_limits and not args.recorded_map:
        parser.error('--legacy-velocity-limits requires a recorded map')
    if args.preserve_curvature and not args.legacy_velocity_limits:
        parser.error('--preserve-curvature requires --legacy-velocity-limits')
    if args.replan_from_grid and (not args.staged_start or os.getenv('ROS_DOMAIN_ID') != '216'):
        parser.error('--replan-from-grid requires staged start in replay domain 216')
    if (args.aligned_planner or args.exact_goal_endpoint) and not args.replan_from_grid:
        parser.error('aligned planner options require --replan-from-grid')
    if not math.isfinite(args.initial_yaw_deg):
        parser.error('--initial-yaw-deg must be finite')
    plan = json.loads(args.report.read_text())
    recorded_map, start = None, None
    path_yaws = None
    if args.recorded_map:
        if (not (args.finish or args.cancel_at_x is not None)
                or args.drop_scan or args.drop_commands or args.inject_obstacle):
            parser.error('--recorded-map requires finish or point cancellation with no injected obstacle')
        recorded_map = RecordedMap(args.recorded_map)
        detour = dict(path=plan['path_points'])
        path_yaws = plan.get('path_yaws_rad')
        if path_yaws is not None and (len(path_yaws) != len(detour['path'])
                                     or not all(map(math.isfinite, path_yaws))):
            parser.error('recorded path headings must be finite and match the point count')
        start = plan['recorded_start_xy_yaw'][:2]
        args.initial_yaw_deg = math.degrees(plan['recorded_start_xy_yaw'][2])
    else:
        detour = plan['detour']
    if args.cancel_at_x is not None and (
        args.finish or not detour['path'][0][0] < args.cancel_at_x < detour['path'][-1][0]
    ):
        parser.error('--cancel-at-x requires cancellation mode and an interior route x')
    rclpy.init()
    node = rclpy.create_node('bypass_tracking_fixture')

    def replan_at_pose(planner, pose, wait):
        with tempfile.TemporaryDirectory() as temp:
            reference = Path(temp) / 'start.json'
            reference.write_text(json.dumps(dict(recorded_start_xy_yaw=pose, goal_xy=plan['goal_xy'])))
            output = args.output.with_name(f'{args.output.stem}-{planner}.json')
            command = [sys.executable, str(Path(__file__).with_name('check_recorded_planners.py')),
                       str(args.replan_from_grid), str(args.recorded_map), str(reference),
                       str(output), '--planner', planner]
            if args.exact_goal_endpoint and planner != 'GridBased':
                command.append('--exact-goal-endpoint')
            with subprocess.Popen(command) as child:
                try:
                    wait(lambda: child.poll() is not None, seconds=25.)
                finally:
                    if child.poll() is None:
                        child.terminate()
                if child.returncode:
                    raise RuntimeError(f'{planner} replay planner failed')
            return json.loads(output.read_text())[planner]

    with args.output.with_suffix('.log').open('w') as log:
        process = subprocess.Popen([
            '/opt/ros/humble/lib/nav2_controller/controller_server', '--ros-args',
            '--params-file', str(args.config), '-r', 'cmd_vel:=/bypass_sim/cmd_vel',
        ], stdout=log, stderr=subprocess.STDOUT)
        try:
            result = run(node, detour['path'], args.finish, args.initial_yaw_deg,
                         detour.get('obstacle_y_m', 0.), args.cancel_at_x, args.inject_obstacle,
                         args.lidar_guard, args.drop_scan, args.drop_commands, recorded_map, start,
                         limit_velocity=args.legacy_velocity_limits, staged_start=args.staged_start,
                         stage_scan_fault=args.stage_scan_fault, lookahead=lookahead,
                         align_tangent=args.align_tangent, trace_lookahead=args.trace_lookahead,
                         slow_zone=args.slow_zone, scale_turn=args.scale_zone_turn,
                         path_yaws=path_yaws, preserve_curvature=args.preserve_curvature,
                         replan_at_pose=replan_at_pose if args.replan_from_grid else None,
                         aligned_planner=args.aligned_planner or 'Hybrid15')
            args.output.write_text(json.dumps(result, indent=2) + '\n')
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()
