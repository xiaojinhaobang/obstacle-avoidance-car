from collections import deque
import json
import math
from pathlib import Path
from statistics import mean
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformListener


def yaw(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


rclpy.init()
node = rclpy.create_node('stationary_chain_observer')
buffer = Buffer()
listener = TransformListener(buffer, node)
pending = deque(maxlen=60)
times = {key: [] for key in ('wheel', 'imu', 'ekf', 'scan')}
ages = {key: [] for key in times}
wheel, imu, ekf = [], [], []


def note(key, message):
    stamp = Time.from_msg(message.header.stamp).nanoseconds
    times[key].append(stamp)
    ages[key].append((node.get_clock().now().nanoseconds - stamp) * 1e-9)


def wheel_odom(msg):
    note('wheel', msg)
    wheel.append((msg.twist.twist.linear.x, msg.twist.twist.angular.z))


def body_imu(msg):
    note('imu', msg)
    imu.append(msg.angular_velocity.z)


def fused_odom(msg):
    note('ekf', msg)
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    ekf.append((p.x, p.y, yaw(q), msg.twist.twist.linear.x, msg.twist.twist.angular.z))


def scan(msg):
    note('scan', msg)
    pending.append((Time.from_msg(msg.header.stamp), msg.header.frame_id))


node.create_subscription(Odometry, '/odom', wheel_odom, qos_profile_sensor_data)
node.create_subscription(Imu, '/imu/data', body_imu, qos_profile_sensor_data)
node.create_subscription(Odometry, '/odometry/filtered', fused_odom, qos_profile_sensor_data)
node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
links = (('map', 'odom'), ('odom', 'base_link'), ('base_link', 'laser_link'), ('map', 'laser_link'))
matched = []
publishers_max = 0
try:
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        publishers_max = max(publishers_max, sum(node.count_publishers(topic) for topic in
                                                 ('/cmd_vel', '/cmd_vel_imu_commissioning', '/cmd_vel_manual')))
        if pending:
            stamp, frame = pending[0]
            if frame != 'laser_link':
                raise RuntimeError(f'Unexpected laser frame {frame}')
            if all(buffer.can_transform(target, source, stamp) for target, source in links):
                for target, source in links:
                    buffer.lookup_transform(target, source, stamp)
                matched.append(stamp.nanoseconds)
                pending.popleft()
            elif node.get_clock().now().nanoseconds - stamp.nanoseconds > 500_000_000:
                pending.popleft()

    def stream(key):
        stamps = times[key]
        return {'samples': len(stamps),
                'rate_hz': (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0]) if len(stamps) > 1 else None,
                'monotonic_stamps': len(stamps) > 1 and all(a < b for a, b in zip(stamps, stamps[1:])),
                'arrival_minus_header_s_min_max': [min(ages[key]), max(ages[key])] if stamps else None}

    matched_stamps = set(matched)
    report = {'streams': {key: stream(key) for key in times},
              'tf_chain_checked_at_scan_stamps': ['/'.join(pair) for pair in links],
              'tf_matching_scan_stamps': len(matched),
              'tf_unmatched_scan_indices': [i for i, stamp in enumerate(times['scan']) if stamp not in matched_stamps],
              'velocity_publishers_max': publishers_max,
              'wheel_peak_absolute_vx_wz': [max(map(abs, column)) for column in zip(*wheel)],
              'imu_body_yaw_rate_mean_dps': math.degrees(mean(imu)) if imu else None,
              'ekf_peak_absolute_vx_wz': [max(abs(p[i]) for p in ekf) for i in (3, 4)] if ekf else None,
              'ekf_position_change_m': max(math.dist(ekf[0][:2], p[:2]) for p in ekf) if ekf else None,
              'ekf_yaw_change_deg': max(abs(math.degrees(math.remainder(p[2] - ekf[0][2], math.tau)))
                                        for p in ekf) if ekf else None}
    Path(sys.argv[1]).write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report), flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
