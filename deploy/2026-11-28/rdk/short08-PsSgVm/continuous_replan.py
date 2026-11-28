"""Request and validate a curved Nav2 path after a confirmed stop.

The caller owns localization, obstacle updates, stop confirmation and command
arbitration. This module never enables motion or publishes velocity commands.
"""
import math
import time
from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from rclpy.action import ActionClient
from rclpy.time import Time

from check_planning import cell_cost, check_pose_path
from continuous_path_check import check_swept_circle, goal_endpoint_matches
from follow_path import path_digest


# Keep the validated sweep wider than the allowed tracking offset.
TRACKING_OFFSET_LIMIT_M = .03

class StoppedReplanner:
    def __init__(self, node):
        self.node = node
        self.planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        self.costmap = node.create_client(GetCostmap, '/global_costmap/get_costmap')

    def request(self, goal, *, stop_confirmed, last_scan_at, obstacle_observation,
                planner_id='GridBased', split_inflation=False, exact_goal=False,
                obstacle_checks=None, timeout=8.0, via=None, comparison=None,
                retreat_m=0., snapshot_only=False, tracking_margin_m=TRACKING_OFFSET_LIMIT_M,
                allow_observed_contact=False):
        """Return the original planner path, its digest, and validation report.

        last_scan_at is a callable returning the latest monotonic scan receipt.
        obstacle_observation contains scan_stamp_ns and map-frame hit_points,
        transformed at the scan stamp after the stop was confirmed.
        The caller must keep spinning and retain unique command ownership.
        """
        n = self.node
        if not math.isfinite(tracking_margin_m) or tracking_margin_m < 0:
            raise ValueError('Invalid tracking margin')
        def scan_fresh():
            timestamp = last_scan_at()
            return timestamp > 0 and 0 <= time.monotonic() - timestamp <= .35

        if not stop_confirmed or not scan_fresh():
            raise RuntimeError('Stop confirmation or fresh scan unavailable')
        scan_stamp_ns = obstacle_observation['scan_stamp_ns']
        hit_points = obstacle_observation['hit_points']
        if scan_stamp_ns <= 0 or not hit_points:
            raise RuntimeError('Post-stop obstacle observation unavailable')
        if any(len(point) != 2 or not all(map(math.isfinite, point)) for point in hit_points):
            raise RuntimeError('Invalid post-stop obstacle coordinates')
        if not (self.planner.server_is_ready() and self.costmap.service_is_ready()):
            raise RuntimeError('Planner or costmap service unavailable')
        if n.grid is None or not n.buffer.can_transform('map', 'base_link', Time()):
            raise RuntimeError('Map or live base transform unavailable')

        actual = n.map_pose() if comparison is None else comparison['stop_pose']
        x, y, yaw = actual
        start = (x - retreat_m * math.cos(yaw), y - retreat_m * math.sin(yaw), yaw)
        target = (goal.pose.position.x, goal.pose.position.y)
        if goal.header.frame_id != 'map' or not all(map(math.isfinite, (*start, *target))):
            raise RuntimeError('Invalid goal or current pose')
        if not n.spin_until(lambda: self.costmap.service_is_ready(), timeout):
            raise RuntimeError('Costmap service unavailable')
        costmap = n.await_result(self.costmap.call_async(GetCostmap.Request()), timeout).map

        def check_obstacle_update(current):
            meta = current.metadata
            stamp = meta.update_time.sec * 1_000_000_000 + meta.update_time.nanosec
            # At least one observed return must actually be marked lethal; an
            # updated but disconnected obstacle layer is not evidence of a hit.
            marked = [cell_cost(current.data, meta.origin.position, meta.resolution,
                                meta.size_x, meta.size_y, point) for point in hit_points]
            if obstacle_checks is not None:
                obstacle_checks.append(dict(scan_stamp_ns=scan_stamp_ns, update_stamp_ns=stamp,
                    costmap_stamp_ns=Time.from_msg(current.header.stamp).nanoseconds,
                    costmap_frame=current.header.frame_id, hit_count=len(hit_points),
                    hit_values={str(value): marked.count(value) for value in set(marked)}))
            if current.header.frame_id != 'map' or stamp <= scan_stamp_ns:
                raise RuntimeError('Global costmap is older than the post-stop scan')
            if not any(value == 254 for value in marked):
                raise RuntimeError('Post-stop obstacle absent from global costmap')

        check_obstacle_update(costmap)
        if comparison is not None:
            meta = costmap.metadata
            geometry = (meta.size_x, meta.size_y, meta.resolution,
                        (meta.origin.position.x, meta.origin.position.y))
            info = n.grid.info
            static = (info.width, info.height, info.resolution,
                      (info.origin.position.x, info.origin.position.y))
            snapshot = dict(geometry=geometry, cells=list(costmap.data),
                            static_geometry=static, static_cells=list(n.grid.data))
            if comparison.setdefault('costmap_snapshot', snapshot) != snapshot:
                raise RuntimeError('Costmap changed during start comparison')
            if snapshot_only:
                for origin in (meta.origin, info.origin):
                    q = origin.orientation
                    if max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w) - 1.)) > 1e-6:
                        raise RuntimeError('Rotated grid origin is unsupported')
                return None, snapshot
            if retreat_m and not check_swept_circle(
                    [actual[:2], start[:2]], (n.grid.data, static),
                    (costmap.data, geometry), math.hypot(.1325, .0915) + TRACKING_OFFSET_LIMIT_M,
                    inflation_center_margin=TRACKING_OFFSET_LIMIT_M):
                raise RuntimeError('Predicted reverse segment failed clearance')
        original = None

        def compute(destination, seed=None):
            request = ComputePathToPose.Goal()
            request.planner_id = planner_id
            request.use_start = seed is not None
            if seed is not None:
                request.start = seed
            request.goal = destination
            handle = n.await_result(self.planner.send_goal_async(request), timeout)
            if not handle.accepted:
                raise RuntimeError('Planner rejected path request')
            result = n.await_result(handle.get_result_async(), timeout)
            return result.status, result.result.path

        def request_path(_start, _goal):
            nonlocal original
            if not via:
                seed = None
                if comparison is not None:
                    seed = PoseStamped()
                    seed.header.frame_id = 'map'
                    seed.pose.position.x, seed.pose.position.y = start[:2]
                    seed.pose.orientation.z = math.sin(yaw / 2)
                    seed.pose.orientation.w = math.cos(yaw / 2)
                status, original = compute(goal, seed)
            else:
                seed = None
                for destination in (*via, goal):
                    status, leg = compute(destination, seed)
                    if (status != GoalStatus.STATUS_SUCCEEDED or not leg.poses
                            or leg.header.frame_id != 'map'):
                        return status, []
                    if seed is None:
                        original = leg
                    else:
                        a, b = seed.pose, leg.poses[0].pose
                        if math.hypot(a.position.x - b.position.x, a.position.y - b.position.y) > .001:
                            raise RuntimeError('Waypoint legs do not meet at the same grid center')
                        dot = abs(sum(getattr(a.orientation, k) * getattr(b.orientation, k)
                                      for k in ('x', 'y', 'z', 'w')))
                        if dot < math.cos(math.radians(5) / 2):
                            raise RuntimeError('Waypoint legs disagree on passing heading')
                        original.poses.extend(leg.poses[1:])
                    seed = deepcopy(leg.poses[-1])
                    seed.header = leg.header
            points = [(pose.pose.position.x, pose.pose.position.y) for pose in original.poses]
            return status, points

        report = {}
        check_pose_path(report, start[:2], target, n.grid, costmap, request_path)
        n.report['replan_diagnostics'] = {
            'plan_status': report.get('plan_status'),
            'path_usable': report.get('path_usable'),
            'start_map_value': report.get('start_map_value'),
            'start_cost': report.get('start_cost'),
            'path_max_cost': report.get('path_max_cost'),
            'path_all_known_free': report.get('path_all_known_free'),
            'path_start_error_m': report.get('path_start_error_m'),
            'path_goal_error_m': report.get('path_goal_error_m'),
            'scan_fresh': scan_fresh(),
            'path_frame': original.header.frame_id if original is not None else None,
        }
        if (original is None or original.header.frame_id != 'map'
                or report['plan_status'] != GoalStatus.STATUS_SUCCEEDED
                or not report['path_usable'] or report['start_map_value'] != 0
                or report['start_cost'] is None or report['start_cost'] >= 253
                or not scan_fresh()):
            raise RuntimeError('Replanned path or sensor freshness check failed')
        costmap = n.await_result(self.costmap.call_async(GetCostmap.Request()), timeout).map
        check_obstacle_update(costmap)
        if comparison is not None and list(costmap.data) != snapshot['cells']:
            raise RuntimeError('Costmap changed during start comparison')
        info, meta = n.grid.info, costmap.metadata
        for origin in (info.origin, meta.origin):
            q = origin.orientation
            if abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or abs(q.z) > 1e-6 or abs(abs(q.w) - 1) > 1e-6:
                raise RuntimeError('Rotated grid origin is unsupported')
        if n.grid.header.frame_id != 'map' or costmap.header.frame_id != 'map':
            raise RuntimeError('Grid and costmap must be in the map frame')
        grid_geometry = (info.width, info.height, info.resolution,
                         (info.origin.position.x, info.origin.position.y))
        cost_geometry = (meta.size_x, meta.size_y, meta.resolution,
                         (meta.origin.position.x, meta.origin.position.y))
        points = report['path_points']
        if not goal_endpoint_matches(points[-1], target, cost_geometry,
                                     allow_cell_center=planner_id == 'Hybrid15'):
            raise RuntimeError('Planner endpoint does not match the requested goal cell')
        if exact_goal:
            report['planner_endpoint_xy'] = points[-1]
            points[-1] = target
            original.poses[-1].pose.position.x, original.poses[-1].pose.position.y = target
            original.poses[-1].pose.orientation = goal.pose.orientation
        route = [start[:2], *points, target]
        radius = math.hypot(.1125 + .02, .0715 + .02) + tracking_margin_m
        sweep_costs = costmap.data
        contact_cells = set()
        if allow_observed_contact:
            for px, py in hit_points:
                col = math.floor((px - meta.origin.position.x) / meta.resolution)
                row = math.floor((py - meta.origin.position.y) / meta.resolution)
                if 0 <= col < meta.size_x and 0 <= row < meta.size_y:
                    contact_cells.add((col, row))
            sweep_costs = list(costmap.data)
            for col, row in contact_cells:
                index = row * meta.size_x + col
                if sweep_costs[index] == 254:
                    sweep_costs[index] = 0
        report['allowed_observed_contact_cells'] = sorted(contact_cells)
        conflict = {}
        if not check_swept_circle(route, (n.grid.data, grid_geometry),
                                  (sweep_costs, cost_geometry), radius,
                                  inflation_center_margin=(
                                      tracking_margin_m if split_inflation else None),
                                  conflict=conflict, sample_step=.002):
            n.report['sweep_conflict'] = dict(conflict, planner_id=planner_id,
                                              route_xy=route)
            raise RuntimeError('Swept padded footprint intersects nonfree space')
        report['swept_footprint_radius_m'] = radius
        report['planner_id'] = planner_id
        report['tracking_margin_m'] = tracking_margin_m
        report['tracking_offset_limit_m'] = tracking_margin_m
        report['planner_path_sha256'] = path_digest(original)
        return original, report
