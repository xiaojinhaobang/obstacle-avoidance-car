"""Ask Nav2 for paths without starting a controller or publishing commands."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathThroughPoses, ComputePathToPose
from nav2_msgs.srv import GetCostmap
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile

from check_localization import yaw


# Padded body corner radius (0.161 m) plus half the 0.01 m sampling interval.
PATH_HALF_WIDTH_M = .17
# Leave margin to the straight-track entry limit of 0.35 rad.
SINGLE_ALIGNMENT_RAD = .20


def points_between(a, b):
    count = max(1, math.ceil(math.dist(a, b) / .01))
    return [(a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
            for i in range(count + 1)]


def cell_cost(data, origin, resolution, width, height, xy):
    col = math.floor((xy[0] - origin.x) / resolution)
    row = math.floor((xy[1] - origin.y) / resolution)
    if not (0 <= col < width and 0 <= row < height):
        return None
    return data[row * width + col]


def clear_straight_path(grid, start, goal, clearance):
    """Return a sampled chord when the swept, padded footprint lies in known free cells."""
    info = grid.info
    origin = info.origin.position
    points = points_between(start, goal)
    for x, y in points:
        first_col = math.floor((x - clearance - origin.x) / info.resolution)
        last_col = math.floor((x + clearance - origin.x) / info.resolution)
        first_row = math.floor((y - clearance - origin.y) / info.resolution)
        last_row = math.floor((y + clearance - origin.y) / info.resolution)
        if (first_col < 0 or first_row < 0 or last_col >= info.width or last_row >= info.height):
            return []
        for row in range(first_row, last_row + 1):
            offset = row * info.width
            if any(grid.data[offset + first_col:offset + last_col + 1]):
                return []
    return points


def check_pose_path(report, start, goal, grid, costs, request):
    info = grid.info
    meta = costs.metadata
    report['goal_xy'] = goal
    report['map_counts'] = {str(value): grid.data.count(value) for value in (-1, 0, 100)}
    report['start_cost'] = cell_cost(costs.data, meta.origin.position, meta.resolution,
                                     meta.size_x, meta.size_y, start)
    report['start_map_value'] = cell_cost(grid.data, info.origin.position, info.resolution,
                                          info.width, info.height, start)
    if (meta.size_x, meta.size_y, meta.resolution) != (info.width, info.height, info.resolution):
        raise RuntimeError('static costmap geometry differs from the loaded map')
    status, path = request(None, goal)
    samples = [p for a, b in zip(path, path[1:]) for p in points_between(a, b)]
    sampled_costs = [cell_cost(costs.data, meta.origin.position, meta.resolution,
                              meta.size_x, meta.size_y, p) for p in samples]
    report['plan_status'] = status
    report['path_points'] = path
    report['path_length_m'] = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    report['path_max_cost'] = max((255 if cost is None else cost for cost in sampled_costs),
                                  default=None)
    report['path_all_known_free'] = bool(samples) and all(
        cell_cost(grid.data, info.origin.position, info.resolution,
                  info.width, info.height, p) == 0 for p in samples)
    report['path_start_error_m'] = math.dist(start, path[0]) if path else None
    report['path_goal_error_m'] = math.dist(goal, path[-1]) if path else None
    report['path_usable'] = (
        status == GoalStatus.STATUS_SUCCEEDED and report['path_all_known_free']
        and report['path_max_cost'] < 253
        and report['path_start_error_m'] <= math.sqrt(2) * info.resolution
        and report['path_goal_error_m'] <= math.sqrt(2) * info.resolution)


def scan_clearance(capture, route, planner_path):
    import numpy as np

    with np.load(capture, allow_pickle=False) as scans:
        if str(scans['reference_frame']) != 'map':
            raise RuntimeError('corner clearance requires scans in map coordinates')
        ranges = scans['ranges']
        poses = scans['laser_xy_yaw']
        angles = (scans['angle_min'] + np.arange(ranges.shape[1]) * scans['angle_increment'])
        valid = (np.isfinite(ranges) & (ranges >= scans['range_min'])
                 & (ranges < scans['range_max']))
        ranges = np.where(valid, ranges, 0.)
    theta = poses[:, 2, None] + angles
    x = poses[:, 0, None] + ranges * np.cos(theta)
    y = poses[:, 1, None] + ranges * np.sin(theta)
    distance = np.full(ranges.shape, np.inf)
    for path in (route, planner_path):
        for a, b in zip(path, path[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length_sq = dx * dx + dy * dy
            offset_x, offset_y = x - a[0], y - a[1]
            t = np.clip((offset_x * dx + offset_y * dy) / length_sq, 0., 1.) if length_sq else 0.
            distance = np.minimum(distance, np.hypot(offset_x - t * dx, offset_y - t * dy))
    nearest = float(distance[valid].min()) if np.any(valid) else None
    return {'frames': len(ranges), 'min_valid_returns_per_scan': int(valid.sum(axis=1).min()),
            'frames_with_return_in_corridor': int((valid & (distance <= PATH_HALF_WIDTH_M)).any(axis=1).sum()),
            'nearest_return_to_route_m': nearest}


def check_corner(report, pose, via, goal, grid, costs, request, evidence):
    start = (pose.position.x, pose.position.y)
    heading = yaw(pose.orientation)
    first_heading = math.atan2(via[1] - start[1], via[0] - start[0])
    second_heading = math.atan2(goal[1] - via[1], goal[0] - via[0])
    turn = math.degrees(math.remainder(second_heading - first_heading, math.tau))
    route = [start, via, goal]
    report.update(amcl_start_xy_yaw=(*start, heading), corner_xy=via, route_xy=route,
                  leg_lengths_m=[math.dist(a, b) for a, b in zip(route, route[1:])],
                  first_leg_relative_deg=math.degrees(math.remainder(first_heading - heading, math.tau)),
                  corner_turn_deg=turn, corridor_half_width_m=PATH_HALF_WIDTH_M)
    check_pose_path(report, start, goal, grid, costs, request)
    path = report['path_points']
    report['path_corner_error_m'] = min((math.dist(p, via) for p in path), default=None)
    report['footprint_in_known_free_cells'] = all(
        clear_straight_path(grid, a, b, PATH_HALF_WIDTH_M)
        for polyline in (route, path) for a, b in zip(polyline, polyline[1:]))
    checks_passed = check_stationary_clearance(report, evidence, route, path)
    report['passed'] = (
        checks_passed and report['path_usable'] and report['start_map_value'] == 0
        and report['start_cost'] < 253 and report['path_corner_error_m'] <= grid.info.resolution
        and .10 <= report['leg_lengths_m'][0] <= .30 and .40 <= report['leg_lengths_m'][1] <= .50
        and abs(report['first_leg_relative_deg']) <= 25. and -110. <= turn <= -70.
        and report['footprint_in_known_free_cells'])


def check_stationary_clearance(report, evidence, route, path):
    localization = json.loads((evidence / 'localization.json').read_text())
    fit = localization['median_hit_fraction']
    report['localization_fit'] = fit
    report['localization_passed'] = (fit['amcl'] >= .80 and
                                     fit['amcl'] - max(fit['offset_0_5m_x'], fit['offset_0_5rad_yaw']) > .20)
    scan = scan_clearance(evidence / 'scans.npz', route, path)
    report['scan_clearance'] = scan
    return (
        report['localization_passed'] and scan['frames'] == 60
        and scan['min_valid_returns_per_scan'] >= 50 and scan['frames_with_return_in_corridor'] == 0
        and report['velocity_publishers'] == 0)


def check_single_goal(report, pose, goal, grid, costs, request, evidence):
    start = (pose.position.x, pose.position.y)
    heading = yaw(pose.orientation)
    desired = math.atan2(goal[1] - start[1], goal[0] - start[0])
    right_turn = -math.degrees(math.remainder(desired - heading, math.tau))
    route = [start, goal]
    report.update(amcl_start_xy_yaw=(*start, heading), route_xy=route,
                  direct_distance_m=math.dist(start, goal), automatic_heading_rad=desired,
                  initial_right_turn_deg=right_turn,
                  alignment_required=abs(math.radians(right_turn)) > SINGLE_ALIGNMENT_RAD,
                  corridor_half_width_m=PATH_HALF_WIDTH_M)
    check_pose_path(report, start, goal, grid, costs, request)
    path = report['path_points']
    report['footprint_in_known_free_cells'] = all(
        clear_straight_path(grid, a, b, PATH_HALF_WIDTH_M)
        for polyline in (route, path) for a, b in zip(polyline, polyline[1:]))
    checks_passed = check_stationary_clearance(report, evidence, route, path)
    report['passed'] = (
        checks_passed and report['path_usable'] and report['start_map_value'] == 0
        and report['start_cost'] < 253 and report['footprint_in_known_free_cells']
        and math.hypot(*start) <= .15 and .45 <= report['direct_distance_m'] <= .85
        and (not report['alignment_required'] or 0. < right_turn <= 60.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--recorded-pose', type=Path, help='saved nearby-cell audit report')
    modes.add_argument('--live-goals', nargs=4, type=float,
                       metavar=('FREE_X', 'FREE_Y', 'OCCUPIED_X', 'OCCUPIED_Y'))
    modes.add_argument('--corner-goals', nargs=4, type=float,
                       metavar=('CORNER_X', 'CORNER_Y', 'GOAL_X', 'GOAL_Y'))
    modes.add_argument('--single-goal', nargs=2, type=float, metavar=('GOAL_X', 'GOAL_Y'))
    parser.add_argument('--recorded-goal', nargs=2, type=float, metavar=('X', 'Y'))
    options = parser.parse_args()
    if options.recorded_goal is not None and options.recorded_pose is None:
        parser.error('--recorded-goal requires --recorded-pose')
    recorded_pose = (json.loads(options.recorded_pose.read_text())['first_base_xy_yaw']
                     if options.recorded_pose else None)
    rclpy.init()
    node = rclpy.create_node('stage3_planning_check')
    maps, poses = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
    if recorded_pose is None:
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', poses.append, qos)
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    corner_client = (ActionClient(node, ComputePathThroughPoses, '/compute_path_through_poses')
                     if options.corner_goals else None)
    costmap = node.create_client(GetCostmap, '/global_costmap/get_costmap')
    report = {'passed': False}

    def await_future(future, seconds=8):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('planner or costmap request timed out')
        return future.result()

    def request_path(action_client, message):
        handle = await_future(action_client.send_goal_async(message))
        if not handle.accepted:
            return None, []
        response = await_future(handle.get_result_async())
        return response.status, [(p.pose.position.x, p.pose.position.y)
                                 for p in response.result.path.poses]

    def request(start, goal):
        message = ComputePathToPose.Goal()
        message.planner_id = 'GridBased'
        message.use_start = start is not None
        for pose, xy in ((message.start, start), (message.goal, goal)):
            if xy is not None:
                pose.header.frame_id = 'map'
                pose.pose.position.x, pose.pose.position.y = xy
                pose.pose.orientation.w = 1.0
        return request_path(client, message)

    try:
        deadline = time.monotonic() + 12
        while not (maps and (recorded_pose is not None or poses)
                   and client.server_is_ready() and costmap.service_is_ready()
                   and (corner_client is None or corner_client.server_is_ready())):
            if time.monotonic() >= deadline:
                raise RuntimeError('map, AMCL pose, planner or costmap service unavailable')
            rclpy.spin_once(node, timeout_sec=.05)

        grid = maps[-1]
        info = grid.info
        use_map = lambda xy: cell_cost(grid.data, info.origin.position, info.resolution,
                                      info.width, info.height, xy)
        costs = await_future(costmap.call_async(GetCostmap.Request())).map
        if options.single_goal is not None:
            report['velocity_publishers'] = sum(node.count_publishers(t) for t in
                                               ('/cmd_vel', '/cmd_vel_imu_commissioning', '/stage3/follow_cmd'))
            check_single_goal(report, poses[-1].pose.pose, tuple(options.single_goal), grid, costs,
                              request, options.report.parent)
            return 0 if report['passed'] else 2
        if corner_client is not None:
            via = tuple(options.corner_goals[:2])
            goal = tuple(options.corner_goals[2:])
            pose = poses[-1].pose.pose

            def request_corner(start, goal):
                message = ComputePathThroughPoses.Goal(planner_id='GridBased', use_start=False)
                approach_heading = math.atan2(via[1] - pose.position.y, via[0] - pose.position.x)
                turn_heading = math.atan2(goal[1] - via[1], goal[0] - via[0])
                for xy, heading in ((via, approach_heading), (goal, turn_heading)):
                    point = PoseStamped()
                    point.header.frame_id = 'map'
                    point.pose.position.x, point.pose.position.y = xy
                    point.pose.orientation.z = math.sin(heading / 2)
                    point.pose.orientation.w = math.cos(heading / 2)
                    message.goals.append(point)
                return request_path(corner_client, message)

            report['velocity_publishers'] = sum(node.count_publishers(t) for t in
                                               ('/cmd_vel', '/cmd_vel_imu_commissioning', '/stage3/follow_cmd'))
            check_corner(report, pose, via, goal, grid, costs, request_corner, options.report.parent)
            return 0 if report['passed'] else 2
        if recorded_pose is not None:
            report['recorded_start_xy_yaw'] = recorded_pose
            goal = tuple(options.recorded_goal or (.5719, -.2423))
            check_pose_path(report, tuple(recorded_pose[:2]), goal, grid, costs, request)
            report['velocity_publishers'] = sum(node.count_publishers(t) for t in
                                               ('/cmd_vel', '/cmd_vel_imu_commissioning'))
            # A rejected plan on the original map is a valid comparison result.
            report['passed'] = report['velocity_publishers'] == 0
            return 0 if report['passed'] else 2
        if options.live_goals is not None:
            pose = poses[-1].pose.pose
            start = (pose.position.x, pose.position.y)
            goal = tuple(options.live_goals[:2])
            blocked = tuple(options.live_goals[2:])
            report['amcl_start_xy_yaw'] = (*start, yaw(pose.orientation))
            report['occupied_goal_xy'] = blocked
            if use_map(goal) != 0 or use_map(blocked) != 100:
                raise RuntimeError('the live test goals must be in free and occupied cells respectively')
            check_pose_path(report, start, goal, grid, costs, request)
            blocked_status, blocked_path = request(None, blocked)
            report['occupied_goal_status'] = blocked_status
            report['velocity_publishers'] = sum(node.count_publishers(t) for t in
                ('/cmd_vel', '/cmd_vel_imu_commissioning'))
            report['passed'] = (report['path_usable'] and report['start_map_value'] == 0
                                and report['start_cost'] < 253
                                and blocked_status != GoalStatus.STATUS_SUCCEEDED and not blocked_path
                                and report['velocity_publishers'] == 0)
            return 0 if report['passed'] else 2
        metadata = costs.metadata
        use_costmap = lambda xy: cell_cost(costs.data, metadata.origin.position, metadata.resolution,
                                          metadata.size_x, metadata.size_y, xy)
        actual = poses[-1].pose.pose.position
        report['amcl_start_cost'] = use_costmap((actual.x, actual.y))
        origin = (-.1281, .0077)
        goal = (.5719, -.2423)
        blocked = (.0719, -.0423)
        report['check_start'] = origin
        report['check_goal'] = goal
        report['direct_line_occupied'] = any(use_map(p) == 100 for p in points_between(origin, goal))
        assert report['direct_line_occupied'] and use_map(blocked) == 100, report
        status, path = request(origin, goal)
        report['plan_status'] = status
        report['path_points'] = path
        report['path_length_m'] = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        report['path_through_nonfree'] = any(use_map(p) != 0 for a, b in zip(path, path[1:])
                                             for p in points_between(a, b))
        report['path_max_cost'] = max((use_costmap(p) for a, b in zip(path, path[1:])
                                       for p in points_between(a, b)), default=None)
        blocked_status, blocked_path = request(origin, blocked)
        report['occupied_goal_status'] = blocked_status
        report['velocity_publishers'] = sum(node.count_publishers(topic) for topic in
            ('/cmd_vel', '/cmd_vel_imu_commissioning'))
        report['passed'] = (status == GoalStatus.STATUS_SUCCEEDED and len(path) > 1 and
                            not report['path_through_nonfree'] and report['path_max_cost'] < 253 and
                            blocked_status != GoalStatus.STATUS_SUCCEEDED and not blocked_path and
                            report['velocity_publishers'] == 0)
    finally:
        options.report.write_text(json.dumps(report, indent=2))
        print(json.dumps({k: v for k, v in report.items() if k != 'path_points'}), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 2


if __name__ == '__main__':
    sys.exit(main())
