"""Compare hypothetical starts against one live costmap without commanding motion."""
import argparse
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile

from continuous_path_check import check_swept_circle, goal_endpoint_matches


def geometry(info, width, height):
    return width, height, info.resolution, (info.origin.position.x, info.origin.position.y)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('localization', type=Path)
    args = parser.parse_args()
    loc = json.loads(args.localization.read_text())
    scores = loc['median_hit_fraction']
    if (scores['amcl'] < .80 or
            scores['amcl'] <= max(scores['offset_0_5m_x'], scores['offset_0_5rad_yaw']) + .20
            or loc['velocity_publishers']):
        raise RuntimeError('Stationary localization or command isolation failed')
    x, y, heading = loc['amcl_xy_yaw_rad']
    rclpy.init()
    node = rclpy.create_node('compare_stopped_starts')
    grids = []
    node.create_subscription(OccupancyGrid, '/map', grids.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    costs = node.create_client(GetCostmap, '/global_costmap/get_costmap')

    def result(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
        if not future.done():
            raise RuntimeError('Planner or costmap request timed out')
        return future.result()

    def pose(px, py, yaw):
        point = PoseStamped()
        point.header.frame_id = 'map'
        point.pose.position.x, point.pose.position.y = px, py
        point.pose.orientation.z, point.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return point

    try:
        if not costs.wait_for_service(timeout_sec=8.) or not client.wait_for_server(timeout_sec=8.):
            raise RuntimeError('Planner services unavailable')
        costmap = result(costs.call_async(GetCostmap.Request())).map
        if not grids or grids[-1].header.frame_id != 'map' or costmap.header.frame_id != 'map':
            raise RuntimeError('Map or costmap unavailable')
        grid = grids[-1]
        info, meta = grid.info, costmap.metadata
        static = grid.data, geometry(info, info.width, info.height)
        live = costmap.data, geometry(meta, meta.size_x, meta.size_y)
        target = (.70, 0.)
        radius = math.hypot(.1325, .0915) + .03
        report = dict(start=[x, y, heading], target=target,
                      costmap_stamp_ns=meta.update_time.sec * 10**9 + meta.update_time.nanosec,
                      candidates=[])
        for back_m in (0., .05, .10, .15):
            start = (x - back_m * math.cos(heading), y - back_m * math.sin(heading))
            row = dict(back_m=back_m, predicted_start=start)
            report['candidates'].append(row)
            if back_m:
                conflict = {}
                row['reverse_sweep_ok'] = check_swept_circle(
                    [(x, y), start], static, live, radius,
                    inflation_center_margin=.03, conflict=conflict)
                if conflict:
                    row['reverse_conflict'] = conflict
            request = ComputePathToPose.Goal()
            request.planner_id, request.use_start = 'Hybrid15', True
            request.start, request.goal = pose(*start, heading), pose(*target, 0.)
            handle = result(client.send_goal_async(request))
            if not handle.accepted:
                row['status'] = 'rejected'
                continue
            response = result(handle.get_result_async())
            route = response.result.path
            row['status'] = response.status
            if response.status != 4 or route.header.frame_id != 'map' or len(route.poses) < 2:
                continue
            points = [(p.pose.position.x, p.pose.position.y) for p in route.poses]
            row['goal_matches'] = goal_endpoint_matches(points[-1], target, live[1],
                                                        allow_cell_center=True)
            if not row['goal_matches']:
                continue
            points[-1] = target
            points.insert(0, start)
            conflict = {}
            row['forward_sweep_ok'] = check_swept_circle(
                points, static, live, radius, inflation_center_margin=.03, conflict=conflict)
            row['forward_length_m'] = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            if conflict:
                row['forward_conflict'] = conflict
        print(json.dumps(report))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
