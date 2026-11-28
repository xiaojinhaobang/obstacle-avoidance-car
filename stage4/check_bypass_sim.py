"""Exercise the Nav2 global obstacle layer with synthetic ROS data only."""
import argparse
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml


def trial(node, config, case, obstacle_y, verify_replanner=False, snapshot_dir=None):
    approaching = case == 'approach'
    barrier_x = .40 if approaching else 1.
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = struct.unpack('<f', struct.pack('<f', .05))[0]
    grid.info.width, grid.info.height = 80, 60
    grid.info.origin.position.x, grid.info.origin.position.y = -1., -1.5
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * 4800
    if snapshot_dir is not None:
        grid.data = [100 if row in (0, 59) or col in (0, 79) else 0
                     for row in range(60) for col in range(80)]
    map_pub = node.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    scan_pub = node.create_publisher(LaserScan, '/scan', 10)
    planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    costs = node.create_client(GetCostmap, '/global_costmap/get_costmap')
    lifecycle = node.create_client(ChangeState, '/planner_server/change_state')
    scan = LaserScan()
    scan.header.frame_id = 'laser_link'
    scan.angle_min, scan.angle_increment = -math.pi, math.tau / 720
    scan.angle_max = scan.angle_min + 719 * scan.angle_increment
    scan.range_min, scan.range_max = .04, 4.
    ranges = []
    for i in range(720):
        angle = scan.angle_min + i * scan.angle_increment
        distance = 1 / math.cos(angle) if math.cos(angle) > .1 else math.inf
        hit = case not in ('clear', 'approach') and distance < 4 and (
            case == 'blocked' or abs(distance * math.sin(angle) - obstacle_y) <= .25)
        ranges.append(distance if hit else math.inf)
    scan.ranges = ranges
    grid.header.stamp = node.get_clock().now().to_msg()
    map_pub.publish(grid)
    last_scan_at = 0.
    x = 0.
    speed = 0.
    approach_report = None
    first_scan = None
    tf = TransformBroadcaster(node) if approaching else None

    def wait(predicate, seconds=8, *, require=True):
        nonlocal last_scan_at, first_scan
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            scan.header.stamp = node.get_clock().now().to_msg()
            if approaching:
                transform = TransformStamped()
                transform.header.frame_id, transform.child_frame_id = 'map', 'base_link'
                transform.header.stamp = scan.header.stamp
                transform.transform.translation.x = x
                transform.transform.rotation.w = 1.
                tf.sendTransform(transform)
                if first_scan is None and any(map(math.isfinite, scan.ranges)):
                    first_scan = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
            scan_pub.publish(scan)
            last_scan_at = time.monotonic()
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return
        if require:
            raise RuntimeError(f'{case}: timed out waiting for ROS')

    def result(future):
        wait(future.done)
        return future.result()

    with tempfile.TemporaryFile() as log:
        proc = subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server',
                                 '--ros-args', '--params-file', str(config)], stdout=log, stderr=log)
        try:
            wait(lifecycle.service_is_ready)
            for transition in (1, 3):
                request = ChangeState.Request()
                request.transition.id = transition
                assert result(lifecycle.call_async(request)).success
            wait(lambda: planner.server_is_ready() and costs.service_is_ready())
            if approaching:
                # An empty map and empty global scan establish the pre-injection baseline.
                scan.ranges = [math.inf] * 720
                before = result(costs.call_async(GetCostmap.Request())).map
                assert len(before.data) == 4800
                baseline_marked = {i for i, value in enumerate(before.data) if value == 254}
                assert baseline_marked == {i for i, value in enumerate(grid.data) if value == 100}
                approach_begin = time.monotonic()
                last = approach_begin
                speed = .05
                samples = []
                while time.monotonic() - approach_begin < 5.:
                    now = time.monotonic()
                    x += speed * (now - last)
                    last = now
                    ranges = []
                    for i in range(720):
                        angle = scan.angle_min + i * scan.angle_increment
                        cosine = math.cos(angle)
                        distance = (barrier_x - x) / cosine if cosine > .1 else math.inf
                        ranges.append(distance if distance < 4.
                                      and abs(distance * math.sin(angle) - obstacle_y) <= .25
                                      else math.inf)
                    blocked = any(
                        math.isfinite(distance)
                        and 0 <= distance * math.cos(scan.angle_min + i * scan.angle_increment) < .28
                        and abs(distance * math.sin(scan.angle_min + i * scan.angle_increment)) < .13
                        for i, distance in enumerate(ranges))
                    if blocked:
                        stopped_at = node.get_clock().now().nanoseconds
                        speed = 0.
                    samples.append([now - approach_begin, x, speed])
                    if blocked:
                        break
                    wait(lambda: False, .02, require=False)
                assert speed == 0. and x > .10 and any(v > 0 for _, _, v in samples)
                idle = result(costs.call_async(GetCostmap.Request())).map
                assert {i for i, value in enumerate(idle.data) if value == 254} == baseline_marked
                scan.ranges = ranges
                wait(lambda: first_scan is not None)
                assert first_scan > stopped_at
                approach_report = dict(stop_stamp_ns=stopped_at, first_obstacle_scan_ns=first_scan,
                                       distance_travelled_m=x, barrier_gap_m=barrier_x - x,
                                       speed_samples=samples, baseline_lethal_cells=len(baseline_marked))
            marked = []
            def map_ready():
                current = result(costs.call_async(GetCostmap.Request())).map
                marked[:] = [i for i, value in enumerate(current.data) if value == 254]
                ys = [(i // 80 + .5) * .05 - 1.5 for i in marked]
                if approaching:
                    marked[:] = [index for index in marked if index not in baseline_marked]
                    stamp = current.metadata.update_time
                    update_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                    if marked and update_ns > first_scan:
                        xs = [(i % 80 + .5) * grid.info.resolution - 1. for i in marked]
                        assert all(abs(cx - barrier_x) <= grid.info.resolution for cx in xs)
                        approach_report.update(costmap_update_ns=update_ns, marked_cells=len(marked))
                        if snapshot_dir is not None:
                            import numpy as np
                            cells = np.asarray(grid.data, dtype=np.int8).reshape(60, 80)
                            cells.ravel()[marked] = 100
                            origin = np.array([-1., -1.5])
                            board = origin + (np.array([(i % 80, i // 80) for i in marked]) + .5) * grid.info.resolution
                            np.savez_compressed(snapshot_dir / 'live-grid.npz', grid=cells,
                                                origin=origin, resolution=grid.info.resolution, board=board)
                        return True
                    return False
                return (len(current.data) == 4800 and
                        (not marked if case == 'clear' else bool(marked)) and
                        (case != 'blocked' or min(ys) < -1.35 and max(ys) > 1.35))
            wait(map_ready)
            goal = ComputePathToPose.Goal()
            goal.planner_id = 'GridBased'
            goal.goal.header.frame_id = 'map'
            goal.goal.pose.position.x = 2.
            goal.goal.pose.orientation.w = 1.
            if verify_replanner and case == 'detour':
                from continuous_replan import StoppedReplanner
                from tf2_ros import Buffer, TransformListener
                node.grid = grid
                node.buffer = Buffer()
                listener = TransformListener(node.buffer, node)
                node.map_pose = lambda: (0., 0., 0.)
                node.spin_until = lambda predicate, timeout: wait(predicate, timeout) or True
                node.await_result = lambda future, timeout: (wait(future.done, timeout), future.result())[1]
                replanner = StoppedReplanner(node)
                wait(lambda: replanner.planner.server_is_ready() and replanner.costmap.service_is_ready())
                stamp = node.get_clock().now().nanoseconds
                wait(lambda: node.get_clock().now().nanoseconds > stamp + 1_000_000_000)
                hits = [(1., distance * math.sin(scan.angle_min + i * scan.angle_increment))
                        for i, distance in enumerate(ranges) if math.isfinite(distance)]
                path, report = replanner.request(goal.goal, stop_confirmed=True,
                    last_scan_at=lambda: last_scan_at,
                    obstacle_observation={'scan_stamp_ns': stamp, 'hit_points': hits})
                points = report['path_points']
                assert len(path.poses) == len(points) and any(abs(y - obstacle_y) > .30 for x, y in points if .85 <= x <= 1.15)
                return dict(status=report['plan_status'], marked_cells=len(marked), path=points,
                            planner_path_sha256=report['planner_path_sha256'])
            handle = result(planner.send_goal_async(goal))
            assert handle.accepted
            outcome = result(handle.get_result_async())
            points = [[p.pose.position.x, p.pose.position.y] for p in outcome.result.path.poses]
            assert outcome.status == (6 if case == 'blocked' else 4), (case, outcome.status)
            if approaching:
                start_error = math.dist(points[0], (x, 0.))
                assert start_error <= grid.info.resolution
                assert any(abs(y - obstacle_y) > .30 for x, y in points
                           if abs(x - barrier_x) <= .10)
                if snapshot_dir is not None:
                    reference = dict(recorded_start_xy_yaw=[x, 0., 0.], goal_xy=[2., 0.],
                                     path_points=points)
                    (snapshot_dir / 'live-reference.json').write_text(json.dumps(reference))
                return dict(**approach_report, status=outcome.status, path=points,
                            path_start_error_m=start_error)
            if case == 'detour':
                assert any(abs(y - obstacle_y) > .30 for x, y in points if .85 <= x <= 1.15)
                return dict(status=outcome.status, marked_cells=len(marked), path=points,
                            obstacle_y_m=obstacle_y)
            return dict(status=outcome.status, marked_cells=len(marked), path=points)
        except Exception:
            log.seek(0)
            print(log.read().decode(errors='replace')[-5000:], file=sys.stderr)
            raise
        finally:
            proc.terminate()
            proc.wait(timeout=5)


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '167' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--obstacle-y', type=float, default=0.)
    parser.add_argument('--verify-replanner', action='store_true')
    parser.add_argument('--approach-only', action='store_true')
    parser.add_argument('--snapshot-dir', type=Path,
                        help='Save the freshly marked obstacle and stopped pose for tracking replay')
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.snapshot_dir is not None and not args.approach_only:
        parser.error('--snapshot-dir requires --approach-only')
    if not -1.25 < args.obstacle_y < 1.25:
        parser.error('--obstacle-y must keep the full barrier inside the map')
    params = yaml.safe_load(args.config.read_text())
    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    if 'obstacles' not in costmap['plugins']:
        costmap['plugins'].insert(1, 'obstacles')
    costmap['obstacles'] = dict(plugin='nav2_costmap_2d::ObstacleLayer', observation_sources='scan',
                               scan=dict(topic='/scan', data_type='LaserScan', marking=True,
                                         clearing=True, obstacle_max_range=4.))
    rclpy.init()
    cases = {}
    try:
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp)/'planner.yaml'
            cfg.write_text(yaml.safe_dump(params))
            for case in (('approach',) if args.approach_only else ('clear', 'detour', 'blocked')):
                node = rclpy.create_node('bypass_' + case)
                broadcaster = StaticTransformBroadcaster(node)
                transforms = []
                for parent, child in (('map', 'base_link'), ('base_link', 'laser_link')):
                    if case == 'approach' and child == 'base_link':
                        continue
                    tf = TransformStamped()
                    tf.header.frame_id, tf.child_frame_id = parent, child
                    tf.transform.rotation.w = 1.
                    transforms.append(tf)
                broadcaster.sendTransform(transforms)
                try:
                    cases[case] = trial(node, cfg, case, args.obstacle_y, args.verify_replanner,
                                        args.snapshot_dir)
                finally:
                    node.destroy_node()
    finally:
        rclpy.shutdown()
    args.output.write_text(json.dumps(cases, indent=2))
    print({case: (value['status'], value['marked_cells'], len(value['path'])) for case, value in cases.items()})


if __name__ == '__main__':
    main()
