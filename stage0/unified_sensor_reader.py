#!/usr/bin/env python3
"""One read-only serial owner publishes wheel odometry and timed raw/body IMU."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import serial

from body_yaw_math import project_yaw, validate_rotation
from protocol import ProtocolError
from unified_sensor_core import UnifiedCore

PARAMS = ['serial_device', 'baudrate', 'left_radius_m', 'right_radius_m', 'track_m',
          'counts_per_revolution', 'gyro_range_dps', 'accel_range_g', 'gyro_bias_rad_s',
          'imu_angular_covariance', 'imu_acceleration_covariance', 'rotation',
          'unknown_variance', 'odom_topic', 'raw_imu_topic', 'body_imu_topic',
          'status_topic', 'odom_frame', 'base_frame', 'sensor_frame', 'max_age_s',
          'baseline_seconds', 'simulation_only']


def set_stamp(msg, stamp):
    ns = round(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)


class UnifiedReader(Node):
    def __init__(self, report):
        super().__init__('stage0_unified_sensor_reader', automatically_declare_parameters_from_overrides=True)
        self.port = None
        self.timer = None
        self.core = None
        self.trace = []
        self.report = report
        self.c = {name: self.get_parameter(name).value for name in PARAMS}
        c = self.c
        validate_rotation(c['rotation'])
        if len(c['gyro_bias_rad_s']) != 3 or len(c['imu_angular_covariance']) != 9 or len(c['imu_acceleration_covariance']) != 9:
            raise ValueError('invalid IMU array dimensions')
        if not all(math.isfinite(x) for x in [*c['gyro_bias_rad_s'], *c['imu_angular_covariance'], *c['imu_acceleration_covariance']]):
            raise ValueError('nonfinite sensor parameters')
        if not c['unknown_variance'] > 1e-9 or not .1 <= c['max_age_s'] <= .5 or not 3 <= c['baseline_seconds'] <= 15:
            raise ValueError('explicit conservative variance and bounded startup/freshness required')
        topics = [c[k] for k in ['odom_topic', 'raw_imu_topic', 'body_imu_topic', 'status_topic']]
        if any(not isinstance(t, str) or not t.startswith('/') for t in topics) or len(set(topics)) != 4:
            raise ValueError('four explicit distinct absolute topics required')
        if any(not c[k] for k in ['odom_frame', 'base_frame', 'sensor_frame']):
            raise ValueError('explicit frames required')
        if c['simulation_only'] and not c['serial_device'].startswith('/dev/pts/'):
            raise ValueError('simulation requires a virtual PTY device')
        if subprocess.run(['fuser', c['serial_device']], capture_output=True).stdout.strip():
            raise RuntimeError('serial occupied; no takeover permitted')
        # Discover current owners before opening the port or creating output publishers.
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.05)
        for topic in topics:
            if self.count_publishers(topic):
                raise RuntimeError('existing publisher on ' + topic)
        self.odom = self.create_publisher(Odometry, c['odom_topic'], 100)
        self.raw = self.create_publisher(Imu, c['raw_imu_topic'], 100)
        self.body = self.create_publisher(Imu, c['body_imu_topic'], 100)
        self.status_pub = self.create_publisher(String, c['status_topic'], 10)
        self.port = serial.Serial(c['serial_device'], c['baudrate'], timeout=0, exclusive=True)
        self.core = UnifiedCore(c, time.monotonic(), time.time())
        self.next_status = 0
        self.timer = self.create_timer(.005, self.poll)

    def poll(self):
        mono, wall = time.monotonic(), time.time()
        try:
            if mono >= self.next_status:
                for key in ['odom_topic', 'raw_imu_topic', 'body_imu_topic', 'status_topic']:
                    if self.count_publishers(self.c[key]) != 1:
                        self.core.fail('DUPLICATE_OUTPUT_PUBLISHER: ' + self.c[key])
            data = self.port.read(self.port.in_waiting or 1)
            for kind, stamp, age, sample in self.core.feed(data, mono, wall):
                if kind == 'encoder':
                    self.publish_encoder(stamp, sample)
                    self.trace.append([kind, stamp, age, sample.left, sample.right, sample.dt, sample.vx, sample.wz])
                else:
                    self.publish_imu(stamp, *sample)
                    self.trace.append([kind, stamp, age, *sample[1]])
        except (ProtocolError, OSError, serial.SerialException, ValueError) as exc:
            if self.core.fault is None:
                self.core.fault = str(exc)
            self.get_logger().error(self.core.fault)
        if mono >= self.next_status or self.core.fault:
            msg = String()
            msg.data = json.dumps(self.core.status())
            self.status_pub.publish(msg)
            self.next_status = mono + 1

    def publish_encoder(self, stamp, s):
        m = Odometry()
        set_stamp(m, stamp)
        m.header.frame_id, m.child_frame_id = self.c['odom_frame'], self.c['base_frame']
        m.pose.pose.position.x, m.pose.pose.position.y = s.x, s.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(s.yaw / 2), math.cos(s.yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = s.vx, s.wz
        pose = [0.] * 36
        twist = [0.] * 36
        for i in (0, 7, 14, 21, 28, 35):
            pose[i] = twist[i] = self.c['unknown_variance']
        qvx, qwz = self.core.wheels.quantization_variances(s.dt)
        twist[0] += qvx
        twist[35] += qwz
        m.pose.covariance, m.twist.covariance = pose, twist
        self.odom.publish(m)

    def publish_imu(self, stamp, sample, gyro):
        c = self.c
        raw = Imu()
        set_stamp(raw, stamp)
        raw.header.frame_id = c['sensor_frame']
        raw.angular_velocity.x, raw.angular_velocity.y, raw.angular_velocity.z = gyro
        raw.linear_acceleration.x, raw.linear_acceleration.y, raw.linear_acceleration.z = [v * c['accel_range_g'] * 9.80665 / 32768 for v in sample.accel]
        raw.orientation.w = 1.
        raw.orientation_covariance[0] = -1.
        raw.angular_velocity_covariance = c['imu_angular_covariance']
        raw.linear_acceleration_covariance = c['imu_acceleration_covariance']
        z, covariance = project_yaw(gyro, c['imu_angular_covariance'], c['rotation'], c['unknown_variance'])
        body = Imu()
        body.header.stamp = raw.header.stamp
        body.header.frame_id = c['base_frame']
        body.angular_velocity.z = z
        body.angular_velocity_covariance = covariance
        body.orientation.w = 1.
        body.orientation_covariance[0] = -1.
        body.linear_acceleration_covariance[0] = -1.
        self.raw.publish(raw)
        self.body.publish(body)

    def close(self):
        if self.timer is not None:
            self.timer.cancel()
        if self.port is not None:
            self.port.close()
        result = self.core.status() if self.core else {'fault': 'STARTUP_FAILED'}
        result.update(trace=self.trace, config=self.c, serial_closed=True,
                      covariance_scope='odom 1e6 unknown dynamics plus encoder quantization lower bound; IMU preset unchanged, not tuned EKF weights',
                      velocity_dt_source='MCU ticks * 0.005, never arrival dt')
        Path(self.report).write_text(json.dumps(result, indent=2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=float, default=20)
    p.add_argument('--report', required=True)
    p.add_argument('--clock-timeout', type=float, default=30)
    a, ros_args = p.parse_known_args()
    if not math.isfinite(a.seconds) or not 5 <= a.seconds <= 120 or not 3 <= a.clock_timeout <= 90:
        p.error('bounded 5..120s capture and 3..90s clock wait required')
    from robot_clock import wait_ready
    wait_ready(a.clock_timeout)
    rclpy.init(args=ros_args)
    n = None
    try:
        n = UnifiedReader(a.report)
        until = time.monotonic() + a.seconds
        while time.monotonic() < until and not n.core.fault:
            rclpy.spin_once(n, timeout_sec=.01)
        if not n.core.ready and n.core.fault is None:
            n.core.fault = 'NOT_READY_AT_CAPTURE_END'
    finally:
        if n is not None:
            n.close()
            n.destroy_node()
        rclpy.shutdown()
    if n.core.fault:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
