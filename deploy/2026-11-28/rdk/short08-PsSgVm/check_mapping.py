"""Check live scan, odometry transforms and SLAM output in the isolated ROS domain."""

from collections import deque
import json
import math
from pathlib import Path
import sys
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def save_grid(grid, stem):
    info = grid.info
    width, height = info.width, info.height
    pixels = bytearray()
    for row in range(height - 1, -1, -1):
        # Mid-gray stays between the published free and occupied thresholds.
        pixels.extend(128 if value < 0 else 0 if value >= 65 else 254 if value <= 25 else 128
                      for value in grid.data[row * width:(row + 1) * width])
    stem.with_suffix('.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    origin = info.origin
    yaw = 2 * math.atan2(origin.orientation.z, origin.orientation.w)
    stem.with_suffix('.yaml').write_text(
        f'image: {stem.name}.pgm\nmode: trinary\nresolution: {info.resolution}\n'
        f'origin: [{origin.position.x}, {origin.position.y}, {yaw}]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def main():
    rclpy.init()
    node = Node('stage2_mapping_check')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pending = deque(maxlen=100)
    report = {'scan_frames': 0, 'scan_stamp_tf_matches': 0, 'map': None, 'map_tf': False}
    manual_seconds = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    report_path = Path(sys.argv[1])
    latest_map = None
    odometry = None
    odom_at = matched_at = None
    path = []
    manual_start = None
    dynamic_edges = set()
    expected_edges = {('map', 'odom'), ('odom', 'base_link')}
    allowed_tf_nodes = {'slam_toolbox', 'stage0_model_publisher', 'stage2_wheel_odom'}
    expected_publishers = {
        '/scan': ['bluesea_node'],
        '/tf_static': ['stage0_model_publisher'],
        '/map': ['slam_toolbox'],
    }

    def on_scan(scan):
        report['scan_frames'] += 1
        if scan.header.frame_id == 'laser_link' and scan.ranges:
            pending.append(Time.from_msg(scan.header.stamp))

    def on_map(grid):
        nonlocal latest_map
        latest_map = grid
        report['map'] = {
            'frame': grid.header.frame_id,
            'width': grid.info.width,
            'height': grid.info.height,
            'resolution_m': grid.info.resolution,
            'known_cells': sum(value >= 0 for value in grid.data),
        }

    def on_odom(message):
        nonlocal odometry, odom_at
        pose = message.pose.pose
        odometry = [pose.position.x, pose.position.y,
                    2 * math.atan2(pose.orientation.z, pose.orientation.w)]
        odom_at = time.monotonic()
        if manual_start is not None:
            path.append([odom_at - manual_start, *odometry])

    def on_tf(message):
        for transform in message.transforms:
            dynamic_edges.add((transform.header.frame_id, transform.child_frame_id))

    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    if manual_seconds:
        node.create_subscription(Odometry, '/stage2/wheel_odom', on_odom, 10)
    node.create_subscription(TFMessage, '/tf', on_tf, 100)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', on_map, map_qos)
    end = time.monotonic() + 25
    passed = False
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            now = node.get_clock().now().nanoseconds
            while pending:
                if buffer.can_transform('odom', 'laser_link', pending[0]):
                    pending.popleft()
                    report['scan_stamp_tf_matches'] += 1
                    matched_at = time.monotonic()
                elif now - pending[0].nanoseconds > 10**9:
                    pending.popleft()
                else:
                    break
            report['map_tf'] = bool(buffer.can_transform('map', 'laser_link', Time()))
            if manual_start is not None:
                if (time.monotonic() - odom_at > .5 or time.monotonic() - matched_at > 2):
                    report['capture_fault'] = 'odometry or scan TF stream stale'
                    passed = False
                    print('STOP: mapping data stale', flush=True)
                    break
                continue
            grid = report['map'] or {}
            if report['map_tf'] and report['scan_stamp_tf_matches'] >= 10 and (
                    grid.get('frame') == 'map' and grid['known_cells'] > 0):
                report['publishers'] = {
                    topic: sorted(info.node_name for info in node.get_publishers_info_by_topic(topic))
                    for topic in ('/scan', '/tf', '/tf_static', '/map')
                }
                report['dynamic_edges'] = sorted(dynamic_edges)
                passed = (set(report['publishers']['/tf']) <= allowed_tf_nodes
                          and dynamic_edges == expected_edges
                          and all(report['publishers'][topic] == publishers
                                  for topic, publishers in expected_publishers.items()))
                if passed and not manual_seconds:
                    break
                if passed and odometry is not None:
                    save_grid(latest_map, report_path.with_name('initial'))
                    report['initial_map'] = report['map'].copy()
                    manual_start = time.monotonic()
                    path.append([0.0, *odometry])
                    end = manual_start + manual_seconds
                    print(f'READY: hand-push capture window {manual_seconds}s', flush=True)
    finally:
        if manual_seconds:
            if manual_start is None:
                passed = False
            else:
                save_grid(latest_map, report_path.with_name('final'))
                report_path.with_name('wheel_path.json').write_text(json.dumps(path))
                report['manual_capture'] = {
                    'duration_s': time.monotonic() - manual_start,
                    'travel_m': sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(path, path[1:])),
                    'yaw_motion_deg': math.degrees(sum(abs(math.remainder(b[3] - a[3], 2 * math.pi))
                                                       for a, b in zip(path, path[1:]))),
                    'known_cells_delta': report['map']['known_cells'] - report['initial_map']['known_cells'],
                }
        report['passed'] = passed
        report_path.write_text(json.dumps(report, indent=2))
        print(json.dumps(report), flush=True)
        del listener
        node.destroy_node()
        rclpy.shutdown()
    return 0 if passed else 2


if __name__ == '__main__':
    sys.exit(main())
