"""Compare NavFn and Smac Hybrid on a saved obstacle-overlay map."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile

from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml

from check_bypass_tracking import rotate
from continuous_path_check import check_swept_circle, goal_endpoint_matches

# Match the stage 4 task's 3 cm tracking allowance for this offline comparison.
TRACKING_ALLOWANCE_M = .03


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('grid', type=Path)
    parser.add_argument('reference', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--aligned-from', type=Path,
                        help='Use the post-turn heading from a staged tracking replay')
    parser.add_argument('--planner', choices=('GridBased', 'Hybrid15', 'Hybrid20', 'Hybrid25'),
                        help='Run one planner, typically from within the tracking replay')
    parser.add_argument('--exact-goal-endpoint', action='store_true',
                        help='Replace the final point with the requested goal before sweep checks')
    args = parser.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '216':
        parser.error('requires the localhost-only replay domain 216')

    config = yaml.safe_load(args.config.read_text())
    cost_config = config['global_costmap']['global_costmap']['ros__parameters']
    cost_config['plugins'] = ['static_layer', 'inflation_layer']
    cost_config['robot_base_frame'] = 'recorded_planner_base'
    planners = config['planner_server']['ros__parameters']
    variants = {'GridBased': None, 'Hybrid15': .15, 'Hybrid20': .20, 'Hybrid25': .25}
    if args.planner:
        variants = {args.planner: variants[args.planner]}
    planners['planner_plugins'] = list(variants)
    for name, radius in variants.items():
        if radius is not None:
            planners[name] = dict(plugin='nav2_smac_planner/SmacPlannerHybrid',
                                  motion_model_for_search='DUBIN', angle_quantization_bins=72,
                                  minimum_turning_radius=radius, allow_unknown=False,
                                  lookup_table_size=2., tolerance=0., smooth_path=False)

    reference = json.loads(args.reference.read_text())
    x, y, yaw = reference['recorded_start_xy_yaw']
    if args.aligned_from:
        replay = json.loads(args.aligned_from.read_text())
        stage = replay['stage_start']
        if (replay['status'] != 4 or not stage['follow_goal_sent']
                or stage['displacement_m'] > 1e-6
                or not math.isclose(math.radians(replay['initial_yaw_deg']), yaw)
                or math.dist(replay['trace'][0][:2], (x, y)) > 1e-6):
            parser.error('alignment replay must match the recorded start and turn without translation')
        yaw = math.remainder(yaw + math.radians(stage['turn_deg']), math.tau)
    gx, gy = reference['goal_xy']
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    with np.load(args.grid) as data:
        grid.info.height, grid.info.width = data['grid'].shape
        grid.info.resolution = float(data['resolution'])
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, data['origin'])
        grid.data = data['grid'].astype(np.int8).ravel().tolist()
    grid.info.origin.orientation.w = 1.

    def grid_geometry(width, height, resolution, origin):
        return width, height, resolution, (origin.position.x, origin.position.y)

    saved_geometry = grid_geometry(grid.info.width, grid.info.height, grid.info.resolution,
                                   grid.info.origin)
    footprint_radius = math.hypot(.1325, .0915) + TRACKING_ALLOWANCE_M

    def start_clearance(data, geometry, levels):
        width, height, resolution, (ox, oy) = geometry
        cells = np.asarray(data).reshape(height, width)
        values = {}
        for level in levels:
            rows, cols = np.where(cells == level)
            if rows.size:
                distances = np.hypot(
                    np.maximum(abs(ox + (cols + .5) * resolution - x) - resolution / 2, 0),
                    np.maximum(abs(oy + (rows + .5) * resolution - y) - resolution / 2, 0))
                index = distances.argmin()
                values[level] = dict(distance_m=float(distances[index]),
                                     cell_xy=[ox + (cols[index] + .5) * resolution,
                                              oy + (rows[index] + .5) * resolution])
        return values

    saved_clearance = start_clearance(grid.data, saved_geometry, (-1, 100))

    rclpy.init()
    node = rclpy.create_node('recorded_planner_check')
    publisher = node.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'map', 'recorded_planner_base'
    transform.header.stamp = grid.header.stamp = node.get_clock().now().to_msg()
    transform.transform.translation.x, transform.transform.translation.y = x, y
    rotate(transform.transform.rotation, yaw)
    publisher.publish(grid)
    broadcaster.sendTransform(transform)
    lifecycle = node.create_client(ChangeState, '/planner_server/change_state')
    costs = node.create_client(GetCostmap, '/global_costmap/get_costmap')
    action = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    def result(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=15.)
        if not future.done():
            raise TimeoutError('planner request timed out')
        return future.result()

    cases = {}
    try:
        with tempfile.TemporaryDirectory() as tmp, args.output.with_suffix('.log').open('w') as log:
            settings = Path(tmp) / 'planner.yaml'
            settings.write_text(yaml.safe_dump(config))
            process = subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server',
                                        '--ros-args', '--params-file', str(settings)],
                                       stdout=log, stderr=subprocess.STDOUT)
            try:
                assert lifecycle.wait_for_service(timeout_sec=10.)
                for transition in (1, 3):
                    change = ChangeState.Request()
                    change.transition.id = transition
                    assert result(lifecycle.call_async(change)).success
                assert action.wait_for_server(timeout_sec=10.)
                for name, radius in variants.items():
                    request = ComputePathToPose.Goal()
                    request.planner_id = name
                    request.use_start = True
                    request.start.header.frame_id = request.goal.header.frame_id = 'map'
                    request.start.pose.position.x, request.start.pose.position.y = x, y
                    rotate(request.start.pose.orientation, yaw)
                    request.goal.pose.position.x, request.goal.pose.position.y = gx, gy
                    request.goal.pose.orientation.w = 1.
                    handle = result(action.send_goal_async(request))
                    assert handle.accepted, name
                    outcome = result(handle.get_result_async())
                    poses = outcome.result.path.poses
                    points = [[p.pose.position.x, p.pose.position.y] for p in poses]
                    headings = [2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)
                                for p in poses]
                    planner_endpoint = points[-1][:] if points else None
                    if args.exact_goal_endpoint and len(points) >= 2:
                        if not goal_endpoint_matches(planner_endpoint, (gx, gy), saved_geometry,
                                                     allow_cell_center=radius is not None):
                            raise RuntimeError('Original path endpoint is outside the requested goal cell')
                        points[-1] = [gx, gy]
                        headings[-1] = 0.
                    cost = result(costs.call_async(GetCostmap.Request())).map
                    meta = cost.metadata
                    cost_geometry = grid_geometry(meta.size_x, meta.size_y, meta.resolution,
                                                  meta.origin)
                    assert cost_geometry == saved_geometry
                    assert 254 in cost.data
                    assert (255 in cost.data) == (-1 in grid.data)
                    # Include the measured start and the requested endpoint in the sweep.
                    sweep = [(x, y), *points, (gx, gy)]
                    saved_map = (grid.data, saved_geometry)
                    nav2_map = (cost.data, cost_geometry)
                    first_rejected_segment = first_static_rejected_segment = None
                    static_map_pass = footprint_pass = False
                    physical_sweep_pass = center_envelope_pass = False
                    if outcome.status == 4 and len(points) >= 2:
                        static_map_pass = check_swept_circle(
                            sweep, saved_map, saved_map, footprint_radius)
                        footprint_pass = check_swept_circle(
                            sweep, saved_map, nav2_map, footprint_radius)
                        # Keep lethal and unknown cells in the full body sweep. Cost 253
                        # already accounts for the inscribed radius, so check it against
                        # the center corridor including the tracking allowance.
                        physical_cost = ([0 if value == 253 else value for value in cost.data],
                                         cost_geometry)
                        physical_sweep_pass = check_swept_circle(
                            sweep, saved_map, physical_cost, footprint_radius)
                        center_envelope_pass = check_swept_circle(
                            sweep, saved_map, nav2_map, TRACKING_ALLOWANCE_M)
                        if not footprint_pass:
                            for index, (a, b) in enumerate(zip(sweep, sweep[1:])):
                                if not check_swept_circle([a, b], saved_map, nav2_map,
                                                          footprint_radius):
                                    first_rejected_segment = dict(index=index, start=a, end=b)
                                    break
                        if not static_map_pass:
                            for index, (a, b) in enumerate(zip(sweep, sweep[1:])):
                                if not check_swept_circle([a, b], saved_map, saved_map,
                                                          footprint_radius):
                                    first_static_rejected_segment = dict(index=index, start=a, end=b)
                                    break
                    # At a stationary pose the sweep adds half a sample step, as in the task.
                    nav2_clearance = start_clearance(cost.data, cost_geometry, (253, 254, 255))
                    case = dict(recorded_start_xy_yaw=[x, y, yaw], goal_xy=[gx, gy],
                                planner_endpoint_xy=planner_endpoint,
                                exact_goal_endpoint=args.exact_goal_endpoint,
                                min_turning_radius_m=radius, plan_status=outcome.status,
                                path_points=points, path_yaws_rad=headings,
                                static_map_pass=static_map_pass, footprint_pass=footprint_pass,
                                physical_sweep_pass=physical_sweep_pass,
                                center_envelope_pass=center_envelope_pass,
                                split_check_pass=physical_sweep_pass and center_envelope_pass,
                                first_rejected_segment=first_rejected_segment,
                                first_static_rejected_segment=first_static_rejected_segment,
                                saved_map_start_clearance=saved_clearance,
                                costmap_start_clearance=nav2_clearance,
                                sweep_radius_at_start_m=footprint_radius + .005,
                                blocked_cost_values_at_start=[
                                    level for level, entry in nav2_clearance.items()
                                    if entry['distance_m'] <= footprint_radius + .005],
                                path_length_m=sum(math.dist(a, b) for a, b in zip(points, points[1:])))
                    cases[name] = case
                    if footprint_pass:
                        route = args.output.with_name(f'{args.output.stem}-{name}.json')
                        route.write_text(json.dumps(case, indent=2) + '\n')
            finally:
                process.terminate()
                process.wait(timeout=10.)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    args.output.write_text(json.dumps(cases, indent=2) + '\n')


if __name__ == '__main__':
    main()
