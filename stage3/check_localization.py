"""Initialize AMCL at a supplied pose and compare live scan endpoints to the map."""

import argparse
import json
import math
from pathlib import Path
import statistics
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def near_walls(grid, radius_m):
    width, height = grid.info.width, grid.info.height
    radius = radius_m / grid.info.resolution
    offset = math.ceil(radius)
    neighbors = [(dx, dy) for dx in range(-offset, offset + 1)
                 for dy in range(-offset, offset + 1) if math.hypot(dx, dy) <= radius + 1e-5]
    cells = set()
    for index, value in enumerate(grid.data):
        if value == 100:
            y, x = divmod(index, width)
            cells.update((x+dx, y+dy) for dx, dy in neighbors
                         if 0 <= x+dx < width and 0 <= y+dy < height)
    return cells


def endpoints_score(scan, grid, walls, x, y, theta, *, sectors=None):
    resolution = grid.info.resolution
    origin = grid.info.origin.position
    hits = total = 0
    for index in range(0, len(scan.ranges), 5):
        distance = scan.ranges[index]
        if not math.isfinite(distance) or not scan.range_min <= distance < scan.range_max:
            continue
        angle = theta + scan.angle_min + index * scan.angle_increment
        col = math.floor((x + distance * math.cos(angle) - origin.x) / resolution)
        row = math.floor((y + distance * math.sin(angle) - origin.y) / resolution)
        total += 1
        hit = (col, row) in walls
        hits += hit
        if sectors is not None:
            relative = math.remainder(angle - theta, math.tau)
            sector = int((relative + math.pi / 4) % math.tau / (math.pi / 2))
            counts = sectors[('front', 'left', 'rear', 'right')[sector]]
            counts[0] += int(hit)
            counts[1] += 1
    return hits / total if total else 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--seed', nargs=3, type=float, default=(0., 0., 0.),
                        metavar=('X', 'Y', 'YAW_RAD'))
    parser.add_argument('--stationary', action='store_true',
                        help='request four additional AMCL measurement updates at rest')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('stage3_localization_check')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    seed_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    grids, poses, scans = [], [], []
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', grids.append, map_qos)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', poses.append, map_qos)
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    report = {'seed_xy_yaw_rad': args.seed, 'samples': [], 'connected': False}

    def wait_for(predicate, seconds):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        return bool(predicate())

    try:
        if not wait_for(lambda: grids and scans and seed_pub.get_subscription_count() == 1 and
                        buffer.can_transform('odom', 'laser_link', Time()), 16):
            raise RuntimeError('map, scan, odometry TF or AMCL subscription missing')
        guess = PoseWithCovarianceStamped()
        guess.header.frame_id = 'map'
        guess.header.stamp = node.get_clock().now().to_msg()
        seed_x, seed_y, seed_yaw = args.seed
        guess.pose.pose.position.x = seed_x
        guess.pose.pose.position.y = seed_y
        guess.pose.pose.orientation.z = math.sin(seed_yaw / 2)
        guess.pose.pose.orientation.w = math.cos(seed_yaw / 2)
        mount = buffer.lookup_transform('base_link', 'laser_link', Time()).transform
        seed_laser = (seed_x + math.cos(seed_yaw)*mount.translation.x - math.sin(seed_yaw)*mount.translation.y,
                      seed_y + math.sin(seed_yaw)*mount.translation.x + math.cos(seed_yaw)*mount.translation.y,
                      seed_yaw + yaw(mount.rotation))
        guess.pose.covariance[0] = guess.pose.covariance[7] = .25**2
        guess.pose.covariance[35] = math.radians(15)**2
        seed_pub.publish(guess)
        if not wait_for(lambda: poses and buffer.can_transform('map', 'laser_link', Time()), 12):
            raise RuntimeError('AMCL pose or map TF unavailable')

        grid = grids[-1]
        report['map_counts'] = {str(value): grid.data.count(value) for value in (-1, 0, 100)}
        if args.stationary:
            update = node.create_client(Empty, '/request_nomotion_update')
            if not wait_for(update.service_is_ready, 3):
                raise RuntimeError('AMCL no-motion update service unavailable')
            for _ in range(4):
                pose_count = len(poses)
                response = update.call_async(Empty.Request())
                if not wait_for(lambda: response.done() and len(poses) > pose_count, 3):
                    raise RuntimeError('AMCL did not publish a pose after no-motion update')
                response.result()
            report['amcl_pose_series'] = [
                [msg.pose.pose.position.x, msg.pose.pose.position.y, yaw(msg.pose.pose.orientation)]
                for msg in poses
            ]
            covariance = poses[-1].pose.covariance
            report['amcl_sigma_x_y_yaw'] = [math.sqrt(max(covariance[i], 0.0)) for i in (0, 7, 35)]
        radius_m = .15
        walls = near_walls(grid, radius_m)
        report['endpoint_tolerance_m'] = radius_m
        report['connected'] = True
        sector_totals = {name: {sector: [0, 0] for sector in ('front', 'left', 'rear', 'right')}
                         for name in ('amcl', 'seed')}
        for _ in range(12):
            count = len(scans)
            if not wait_for(lambda: len(scans) > count, 1):
                raise RuntimeError('laser scan stream lost')
            laser = buffer.lookup_transform('map', 'laser_link', Time()).transform
            x, y, theta = laser.translation.x, laser.translation.y, yaw(laser.rotation)
            hypotheses = [(x, y, theta), seed_laser, (x+.5, y, theta), (x, y, theta+.5)]
            report['samples'].append([
                endpoints_score(scans[-1], grid, walls, *pose, sectors=sector_totals.get(name))
                for name, pose in zip(('amcl', 'seed', 'offset_x', 'offset_yaw'), hypotheses)
            ])
        report['sector_hits_and_total'] = sector_totals
        report['median_hit_fraction'] = dict(zip(
            ('amcl', 'seed', 'offset_0_5m_x', 'offset_0_5rad_yaw'),
            (statistics.median(column) for column in zip(*report['samples']))))
        pose = poses[-1].pose.pose
        report['amcl_xy_yaw_rad'] = [pose.position.x, pose.position.y, yaw(pose.orientation)]
        report['pose_messages'] = len(poses)
        report['scan_messages'] = len(scans)
        report['velocity_publishers'] = sum(node.count_publishers(t) for t in
                                           ('/cmd_vel', '/cmd_vel_imu_commissioning'))
    finally:
        args.report.write_text(json.dumps(report, indent=2))
        print(json.dumps({k: v for k, v in report.items() if k != 'samples'}), flush=True)
        del listener
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
