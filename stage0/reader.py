#!/usr/bin/env python3
"""Stage 0 serial reader: no velocity subscription and no serial write path."""
import argparse
import json
import math
import struct
import subprocess
import time
from pathlib import Path
import serial
import yaml
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from protocol import Parser, EncoderStream, StartupTimebase, ProtocolError


class Reader(Node):
    def __init__(self, facts, report, publish_tf=False):
        super().__init__('stage0_serial_reader')
        c = facts['stage0_candidate']
        self.c, self.report = c, report
        self.odom = self.create_publisher(Odometry, facts['topics']['odom']['live_topic'], 10)
        self.imu = self.create_publisher(Imu, facts['topics']['imu']['live_topic'], 10)
        self.status = self.create_publisher(String, '/stage0/status', 10)
        self.tf = TransformBroadcaster(self) if publish_tf else None
        self.stream = EncoderStream(c['left_radius_m'], c['right_radius_m'], c['track_m'], c['encoder_ticks_per_revolution_initial'])
        self.parser = Parser()
        self.startup = StartupTimebase()
        self.accel = None
        self.last_delta = None
        self.began = time.monotonic()
        self.last_status = 0
        self.fault = None
        self.increment_frames = self.imu_frames = 0
        self.trace = []
        self.timing_trace = []
        dev = facts['mcu_protocol']['stable_link']
        if subprocess.run(['fuser', dev], capture_output=True).stdout.strip():
            raise RuntimeError('serial occupied: stop existing base driver first')
        self.port = serial.Serial(dev, facts['mcu_protocol']['baudrate_from_driver'], timeout=0, exclusive=True)
        self.timer = self.create_timer(0.01, self.poll)

    def fail(self, reason):
        if self.fault is None:
            self.get_logger().error(reason)
            self.fault = reason
            self.stream.failed = True

    def poll(self):
        frames = self.parser.feed(self.port.read(self.port.in_waiting or 1))
        for index, (ident, data) in enumerate(frames):
            now = self.get_clock().now()
            stamp = now.nanoseconds * 1e-9
            mono = time.monotonic()
            if ident == 0x0A:
                _, _, seq, flags = struct.unpack('<hhBB', data)
                self.timing_trace.append({'host_stamp': stamp, 'host_monotonic': mono,
                    'seq': seq, 'ticks': flags & 127, 'batch_frames': len(frames), 'batch_index': index,
                    'previous_seq': self.stream.seq, 'previous_stamp': self.stream.stamp,
                    'dt': None if self.stream.stamp is None else stamp-self.stream.stamp,
                    'fault_before': self.fault})
            if ident == 0x0B:
                self.fail('MCU_ENCODER_OVERFLOW')
            elif ident == 0x0A and not self.fault:
                try:
                    self.last_delta = mono
                    if not self.startup.ready:
                        if self.startup.observe(data, stamp):
                            self.stream.update(data, stamp)
                            self.get_logger().info('ENCODER_TIMEBASE_READY: origin established after 3 validated intervals')
                        continue
                    result = self.stream.update(data, stamp)
                    self.last_delta = mono
                    self.increment_frames += 1
                    if result is not None:
                        x, y, yaw, v, w, dt, left, right = result
                        m = Odometry()
                        m.header.stamp = now.to_msg()
                        m.header.frame_id = self.c['odom_frame']
                        m.child_frame_id = self.c['base_frame']
                        m.pose.pose.position.x, m.pose.pose.position.y = x, y
                        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                        m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
                        # Explicitly uncalibrated, not high-confidence fabricated noise.
                        cov = [0.0] * 36
                        for i in (0, 7, 14, 21, 28, 35): cov[i] = self.c['uncalibrated_variance']
                        m.pose.covariance, m.twist.covariance = cov, cov
                        self.odom.publish(m)
                        self.trace.append([stamp, left, right, x, y, yaw, v, w, dt])
                        if self.tf:
                            t = TransformStamped()
                            t.header = m.header
                            t.child_frame_id = m.child_frame_id
                            t.transform.translation.x, t.transform.translation.y = x, y
                            t.transform.rotation = m.pose.pose.orientation
                            self.tf.sendTransform(t)
                except ProtocolError as e: self.fail(str(e))
            elif ident == 3:
                self.accel = (mono, [v * self.c['accel_range_g'] * 9.80665 / 32768 for v in struct.unpack('<hhh', data)])
            elif ident == 4 and self.accel is not None and mono - self.accel[0] < 0.03:
                m = Imu()
                m.header.stamp, m.header.frame_id = now.to_msg(), self.c['imu_frame']
                a = self.accel[1]
                g = [math.radians(v * self.c['gyro_range_dps'] / 32768) - b for v, b in zip(struct.unpack('<hhh', data), self.c['gyro_bias_rad_s'])]
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = g
                m.orientation.w = 1.0
                m.orientation_covariance[0] = -1.0
                m.angular_velocity_covariance = self.c['imu_angular_covariance']
                m.linear_acceleration_covariance = self.c['imu_acceleration_covariance']
                self.imu.publish(m)
                self.imu_frames += 1
                self.accel = None
        mono = time.monotonic()
        if mono - self.began > 2 and self.last_delta is None: self.fail('NO_INCREMENT_PROTOCOL: old firmware or missing data; no speed fallback')
        if self.last_delta is not None and mono - self.last_delta > 0.5: self.fail('ENCODER_STREAM_STALE')
        if mono - self.last_status > 1:
            self.last_status = mono
            d = {'state': self.fault or ('COLLECTING_UNCALIBRATED' if self.startup.ready else 'INITIALIZING_TIMEBASE'), 'increment_frames': self.increment_frames, 'imu_frames': self.imu_frames, 'discarded_bytes': self.parser.discarded, 'ekf_allowed': False, 'imu_extrinsics_verified': False, 'slip_covariance_adaptation_enabled': False}
            m = String(); m.data = json.dumps(d); self.status.publish(m)
            self.get_logger().info(m.data)

    def close(self):
        self.timer.cancel()
        self.port.close()
        Path(self.report).write_text(json.dumps({'fault': self.fault, 'increments': self.increment_frames, 'imu_frames': self.imu_frames, 'columns': ['host_stamp','left_delta','right_delta','x','y','yaw','vx','wz','dt'], 'trace': self.trace, 'timing_trace': self.timing_trace, 'initialization_frames': self.startup.frames, 'excluded_initialization_counts': self.startup.excluded_counts, 'timebase_ready': self.startup.ready}, indent=2))


def main():
    p = argparse.ArgumentParser(); p.add_argument('--facts', required=True); p.add_argument('--seconds', type=float, default=60); p.add_argument('--report', required=True); p.add_argument('--publish-tf', action='store_true')
    args, ros_args = p.parse_known_args()
    if args.seconds <= 0: raise ValueError('bounded positive capture duration required')
    facts = yaml.safe_load(Path(args.facts).read_text(encoding="utf-8-sig"))
    rclpy.init(args=ros_args)
    guard = Node('stage0_exclusive_guard')
    end = time.monotonic() + 2
    while time.monotonic() < end: rclpy.spin_once(guard, timeout_sec=0.05)
    for key in ('odom', 'imu'):
        topic = facts['topics'][key]['live_topic']
        if guard.count_publishers(topic):
            guard.destroy_node(); rclpy.shutdown()
            raise RuntimeError('existing publisher on ' + topic + ': stop it before this reader')
    if args.publish_tf:
        # A publisher endpoint does not prove edge ownership; require manual TF audit first.
        if not facts['stage0_candidate'].get('exclusive_odom_tf_authorized', False):
            guard.destroy_node(); rclpy.shutdown()
            raise RuntimeError('TF publication not authorized in robot_facts.yaml')
    guard.destroy_node()
    n = Reader(facts, args.report, args.publish_tf)
    try:
        deadline = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < deadline: rclpy.spin_once(n, timeout_sec=0.03)
    finally:
        n.close(); n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
