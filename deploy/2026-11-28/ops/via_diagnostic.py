"""Plan from several stationary start hypotheses using a static costmap copy."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml

from continuous_path_check import check_swept_circle, goal_endpoint_matches


def pose(x, y, yaw):
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x, msg.pose.position.y = x, y
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def main():
    directory = Path(sys.argv[1])
    evidence = json.loads((directory / 'snapshot.json').read_text())
    snap = evidence['costmap_snapshot']
    x, y, yaw = evidence['stop_pose']
    gx, gy, goal_yaw = evidence['goal']
    static = snap['static_cells'], snap['static_geometry']
    live = snap['cells'], snap['geometry']
    radius = math.hypot(.1325, .0915) + .03

    settings = yaml.safe_load(Path(sys.argv[2]).read_text())
    params = settings['global_costmap']['global_costmap']['ros__parameters']
    params.update(robot_base_frame='frozen_base', plugins=['static_layer'],
                  use_maximum=False)
    params['static_layer'].update(map_topic='/frozen_grid', trinary_costmap=False,
                                  lethal_cost_threshold=100, subscribe_to_updates=False)
    config = directory / 'planner.yaml'
    config.write_text(yaml.safe_dump(settings))
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution, origin = live[1]
    grid.info.origin.position.x, grid.info.origin.position.y = origin
    grid.info.origin.orientation.w = 1.
    # StaticLayer scales 0..99 to 0..251. Preserve lethal and unknown exactly;
    # 253 is represented as 99 and checked against the original grid later.
    grid.data = [-1 if c == 255 else 100 if c == 254 else min(99, round(c * 99 / 253))
                 for c in live[0]]
    rclpy.init()
    node = rclpy.create_node('frozen_start_comparison')
    publisher = node.create_publisher(OccupancyGrid, '/frozen_grid', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'map', 'frozen_base'
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.translation.x, transform.transform.translation.y = x, y
    transform.transform.rotation = pose(x, y, yaw).pose.orientation
    publisher.publish(grid)
    broadcaster.sendTransform(transform)
    lifecycle = node.create_client(ChangeState, '/planner_server/change_state')
    planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    def result(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=6.)
        if not future.done():
            raise RuntimeError('Frozen planner request timed out')
        return future.result()

    rows = []
    try:
        with (directory / 'planner.log').open('w') as log:
            with subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server',
                                   '--ros-args', '--params-file', str(config)],
                                  stdout=log, stderr=subprocess.STDOUT) as process:
                try:
                    if not lifecycle.wait_for_service(timeout_sec=8.):
                        raise RuntimeError('Frozen planner lifecycle unavailable')
                    for transition in (1, 3):
                        change = ChangeState.Request()
                        change.transition.id = transition
                        if not result(lifecycle.call_async(change)).success:
                            raise RuntimeError('Frozen planner activation failed')
                    if not planner.wait_for_server(timeout_sec=6.):
                        raise RuntimeError('Frozen planner unavailable')
                    for back in (0., .05, .10, .15):
                        start = x - back * math.cos(yaw), y - back * math.sin(yaw)
                        row = {'retreat_m': back, 'start_xy': start}
                        rows.append(row)
                        if back and not check_swept_circle(
                                [(x, y), start], static, live, radius, inflation_center_margin=.03):
                            row['fault'] = 'Predicted reverse segment failed clearance'
                            continue
                        request = ComputePathToPose.Goal()
                        request.planner_id, request.use_start = 'Hybrid15', True
                        request.start, request.goal = pose(*start, yaw), pose(.28, -.30, -.87)
                        handle = result(planner.send_goal_async(request))
                        if not handle.accepted:
                            row['fault'] = 'Planner rejected request'
                            continue
                        outcome = result(handle.get_result_async())
                        path = outcome.result.path
                        if outcome.status != 4 or path.header.frame_id != 'map' or len(path.poses) < 2:
                            row['fault'] = f'Planner produced no valid path (status {outcome.status})'
                            continue
                        first = path
                        request.start = first.poses[-1]
                        request.start.header = first.header
                        request.goal = pose(gx, gy, goal_yaw)
                        handle = result(planner.send_goal_async(request))
                        if not handle.accepted:
                            row['fault'] = 'Second leg rejected'
                            continue
                        outcome = result(handle.get_result_async())
                        path = outcome.result.path
                        if outcome.status != 4 or len(path.poses) < 2:
                            row['fault'] = 'Second leg unavailable'
                            continue
                        first.poses.extend(path.poses[1:])
                        points = [(p.pose.position.x, p.pose.position.y) for p in first.poses]
                        if not goal_endpoint_matches(points[-1], (gx, gy), live[1],
                                                     allow_cell_center=True):
                            row['fault'] = 'Planner endpoint does not match goal'
                            continue
                        points[-1] = gx, gy
                        route = [start, *points]
                        conflict = {}
                        if not check_swept_circle(route, static, live, radius,
                                                  inflation_center_margin=.03, conflict=conflict):
                            row.update(fault='Forward sweep failed clearance', conflict=conflict)
                            continue
                        row['plan'] = {'path_points': points, 'goal_xy': [gx, gy],
                                       'goal_yaw_rad': goal_yaw}
                        row['total_length_m'] = back + sum(
                            math.dist(a, b) for a, b in zip(route, route[1:]))
                finally:
                    process.terminate()
                    try:
                        process.wait(timeout=3.)
                    except subprocess.TimeoutExpired:
                        process.kill()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (directory / 'result.json').write_text(json.dumps(rows))


if __name__ == '__main__':
    main()
