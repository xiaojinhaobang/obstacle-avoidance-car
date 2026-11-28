#!/usr/bin/env python3
"""Isolated duplex serial owner; motion disabled until explicit enable and zero handshake."""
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
from timed_protocol import HostClock
from unified_sensor_core import UnifiedCore
from protocol import Parser
from command_gate import CommandGate, ZERO_FRAME
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult

PARAMS = ['serial_device', 'baudrate', 'left_radius_m', 'right_radius_m', 'track_m',
          'counts_per_revolution', 'gyro_range_dps', 'accel_range_g', 'gyro_bias_rad_s',
          'imu_angular_covariance', 'imu_acceleration_covariance', 'rotation',
          'unknown_variance', 'odom_topic', 'raw_imu_topic', 'body_imu_topic',
          'status_topic', 'odom_frame', 'base_frame', 'sensor_frame', 'max_age_s',
          'baseline_seconds', 'simulation_only']


def set_stamp(msg, stamp):
    ns = round(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)


class DuplexBridge(Node):
    def __init__(self, report, *, clock_factory=HostClock):
        super().__init__('stage0_duplex_base_bridge', automatically_declare_parameters_from_overrides=True)
        self.port = None
        self.timer = None
        self.core = None
        self.trace = []
        self.fault_read_context = None
        self.report = report
        self.c = {name: self.get_parameter(name).value for name in PARAMS}
        c = self.c
        validate_rotation(c['rotation'])
        if len(c['gyro_bias_rad_s']) != 3 or len(c['imu_angular_covariance']) != 9 or len(c['imu_acceleration_covariance']) != 9:
            raise ValueError('invalid IMU array dimensions')
        if not all(math.isfinite(x) for x in [*c['gyro_bias_rad_s'], *c['imu_angular_covariance'], *c['imu_acceleration_covariance']]):
            raise ValueError('nonfinite sensor parameters')
        if not c['unknown_variance'] > 1e-9 or not .1 <= c['max_age_s'] <= 6.0 or not 3 <= c['baseline_seconds'] <= 15:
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
        self.port = serial.Serial(c['serial_device'], c['baudrate'], timeout=0, write_timeout=.1, exclusive=True)
        self.core = UnifiedCore(c, time.monotonic(), time.time(), clock_factory=clock_factory)
        self.motion = {k: self.get_parameter(k).value for k in ['command_topic', 'enable_motion', 'command_timeout_s', 'mcu_status_timeout_s', 'wheel_limit_mps', 'angular_limit_radps', 'tx_period_s']}
        if self.motion['enable_motion'] is not False:
            raise ValueError('must start disabled; explicitly enable after readiness')
        if not self.motion['command_topic'].startswith('/') or self.motion['command_topic'] in topics:
            raise ValueError('explicit distinct command topic required')
        self.gate = CommandGate(c['track_m'], self.motion['command_timeout_s'], self.motion['mcu_status_timeout_s'], self.motion['wheel_limit_mps'], self.motion['angular_limit_radps'], self.motion['tx_period_s'])
        self.control_parser = Parser()
        self.control_rows, self.command_writes = [], []
        self.command_sub = self.create_subscription(Twist, self.motion['command_topic'], self.receive_command, 1)
        self.add_on_set_parameters_callback(self.set_motion_parameters)
        self.next_status = 0
        self.last_command_state = None
        # Diagnostics: gaps in the Twist stream and longest poll iteration.
        self.last_cmd_rx = None
        self.cmd_max_gap = 0.0
        self.poll_max = 0.0
        self.timer = self.create_timer(.005, self.poll)

    def poll(self):
        poll_started = mono = time.monotonic()
        read_started = read_finished = None
        data = b''
        try:
            if mono >= self.next_status:
                for key in ['odom_topic', 'raw_imu_topic', 'body_imu_topic', 'status_topic']:
                    if self.count_publishers(self.c[key]) != 1:
                        self.core.fail('DUPLICATE_OUTPUT_PUBLISHER: ' + self.c[key])
            read_started = time.monotonic()
            data = self.port.read(self.port.in_waiting or 1)
            # The end of the read is an upper bound on arrival for bytes in this batch.
            read_finished = mono = time.monotonic()
            wall = time.time()
            for ident, payload in self.control_parser.feed(data):
                if ident == 13:
                    self.gate.observe_mcu(payload, mono)
                    self.control_rows.append([mono, payload.hex()])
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
            self.fault_read_context = {
                'poll_started_mono': poll_started,
                'read_started_mono': read_started,
                'read_finished_mono': read_finished,
                'serial_bytes': len(data),
            }
            self.get_logger().error(self.core.fault)
        self.pump_commands(time.monotonic())
        self.poll_max = max(self.poll_max, time.monotonic() - poll_started)
        mcu_state = self.gate.mcu['state'] if self.gate.mcu is not None else None
        command_state = (self.gate.state, mcu_state)
        if mono >= self.next_status or self.core.fault or command_state != self.last_command_state:
            msg = String()
            msg.data = json.dumps(self.snapshot())
            self.status_pub.publish(msg)
            if mono >= self.next_status:
                self.next_status = mono + 1
            self.last_command_state = command_state

    def snapshot(self):
        now = time.monotonic()
        return {**self.core.status(), 'command_gate': self.gate.status(),
                'fault_read_context': self.fault_read_context,
                'cmd_age_ms': None if self.last_cmd_rx is None else round(1000 * (now - self.last_cmd_rx), 1),
                'cmd_max_gap_ms': round(1000 * self.cmd_max_gap, 1),
                'poll_max_ms': round(1000 * self.poll_max, 1),
                'motor_commands_sent': any(bytes.fromhex(r[2]) != ZERO_FRAME for r in self.command_writes)}

    def receive_command(self, msg):
        now = time.monotonic()
        if self.last_cmd_rx is not None:
            self.cmd_max_gap = max(self.cmd_max_gap, now - self.last_cmd_rx)
        self.last_cmd_rx = now
        self.gate.receive(msg.linear.x, msg.angular.z, now,
                          self.count_publishers(self.motion['command_topic']),
                          (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y))

    def set_motion_parameters(self, parameters):
        if any(p.name != 'enable_motion' or type(p.value) is not bool for p in parameters):
            return SetParametersResult(successful=False, reason='only boolean enable_motion is runtime mutable')
        now = time.monotonic()
        if any(p.value for p in parameters) and (not self.core.ready or self.core.fault or not self.gate.mcu_fresh(now)):
            return SetParametersResult(successful=False, reason='sensor READY and fresh new MCU control status required')
        try:
            for p in parameters:
                self.gate.set_enabled(p.value, now)
                self.motion['enable_motion'] = p.value
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def write_command(self, data, label):
        if self.port.write(data) != len(data):
            raise serial.SerialTimeoutException('short serial command write')
        self.command_writes.append([time.monotonic(), label, data.hex()])

    def pump_commands(self, now):
        try:
            ready = self.core.ready and self.core.fault is None
            if self.core.fault and self.gate.enabled:
                self.gate.fail('SENSOR_FAULT: ' + self.core.fault, now)
            owners = self.count_publishers(self.motion['command_topic'])
            data = self.gate.tick(now, ready, owners)
            if data is not None:
                self.write_command(data, self.gate.state)
        except (OSError, serial.SerialException) as exc:
            self.gate.fail('TX_FAILURE: ' + str(exc), now)
            self.core.fault = self.core.fault or 'TX_FAILURE: ' + str(exc)

    def shutdown_zero(self):
        if not self.command_writes and not self.gate.enabled:
            return
        until = time.monotonic() + self.motion['command_timeout_s']
        while time.monotonic() < until:
            try:
                self.write_command(ZERO_FRAME, 'SHUTDOWN_ZERO')
            except (OSError, serial.SerialException):
                break
            time.sleep(self.motion['tx_period_s'])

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
            self.shutdown_zero()
            self.port.close()
        result = self.snapshot() if self.core else {'fault': 'STARTUP_FAILED'}
        result.update(trace=self.trace, config=self.c, serial_closed=True,
                      command_writes=self.command_writes, control_status_rows=self.control_rows, motion_config=self.motion,
                      covariance_scope='odom 1e6 unknown dynamics plus encoder quantization lower bound; IMU preset unchanged, not tuned EKF weights',
                      velocity_dt_source='MCU ticks * 0.005, never arrival dt')
        Path(self.report).write_text(json.dumps(result, indent=2))


def main(*, clock_factory=HostClock):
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
        n = DuplexBridge(a.report, clock_factory=clock_factory)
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
