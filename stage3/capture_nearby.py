"""Save 60 distinct scans and sensor poses at each scan stamp."""

import argparse
from collections import deque
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from check_localization import yaw


def capture(destination, reference_frame):
    rclpy.init()
    node = rclpy.create_node('stage3_nearby_capture')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pending = deque(maxlen=25)
    node.create_subscription(LaserScan, '/scan', pending.append, qos_profile_sensor_data)
    ranges, laser_poses, base_poses, stamps = [], [], [], []
    geometry = None
    try:
        deadline = time.monotonic() + 16
        while len(stamps) < 60 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if not pending:
                continue
            scan = pending[0]
            stamp = Time.from_msg(scan.header.stamp)
            frames = (scan.header.frame_id, 'base_link')
            if not all(buffer.can_transform(reference_frame, frame, stamp) for frame in frames):
                continue
            pending.popleft()
            if stamps and stamp.nanoseconds <= stamps[-1]:
                continue
            scan_geometry = (len(scan.ranges), scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max, scan.header.frame_id)
            if geometry is not None and geometry != scan_geometry:
                raise RuntimeError('scan geometry changed during stationary capture')
            geometry = scan_geometry
            for frame, poses in zip(frames, (laser_poses, base_poses)):
                transform = buffer.lookup_transform(reference_frame, frame, stamp).transform
                poses.append((transform.translation.x, transform.translation.y,
                              yaw(transform.rotation)))
            ranges.append(np.array(scan.ranges, dtype=np.float32))
            stamps.append(stamp.nanoseconds)
        if len(stamps) != 60:
            raise RuntimeError(f'only {len(stamps)}/60 scans had transforms at scan time')
        _, angle_min, increment, range_min, range_max, frame = geometry
        np.savez_compressed(destination, ranges=ranges, laser_xy_yaw=laser_poses,
                            base_xy_yaw=base_poses, stamp_ns=stamps, angle_min=angle_min,
                            angle_increment=increment, range_min=range_min, range_max=range_max,
                            frame_id=frame, reference_frame=reference_frame)
        print(f'{len(stamps)} scans over {(stamps[-1]-stamps[0])/1e9:.3f}s', flush=True)
    finally:
        del listener
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--frame', choices=('map', 'odom'), default='map')
    args = parser.parse_args()
    capture(args.output, args.frame)
