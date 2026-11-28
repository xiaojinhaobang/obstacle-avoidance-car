"""Publish mapping odometry from MCU encoder increments. No command interface."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import serial
from tf2_ros import TransformBroadcaster
import yaml

from encoder_clock import EncoderClock
from encoder_velocity import EncoderVelocity
from protocol import Parser, ProtocolError


class WheelOdom(Node):
    def __init__(self, port, config):
        super().__init__('stage2_wheel_odom')
        self.port = port
        self.wheels = EncoderVelocity(*(config[key] for key in (
            'left_radius_m', 'right_radius_m', 'track_m', 'counts_per_revolution')))
        self.clock = EncoderClock(config['max_age_s'])
        self.max_age = config['max_age_s']
        self.baseline = config['baseline_seconds']
        self.frames = 0
        self.nonzero_frames = 0
        self.discard_at_ready = None
        self.parser = Parser()
        self.odom = self.create_publisher(Odometry, '/stage2/wheel_odom', 10)
        self.tf = TransformBroadcaster(self)
        self.started = time.monotonic()
        self.last_encoder = None
        self.create_timer(.005, self.poll)

    def poll(self):
        data = self.port.read(self.port.in_waiting or 1)
        mono, wall = time.monotonic(), time.time()
        for frame_id, payload in self.parser.feed(data):
            if frame_id == 0x0B:
                raise ProtocolError('encoder overflow')
            if frame_id != 0x0A:
                continue
            sample = self.wheels.update(payload, integrate=self.clock.frozen)
            self.last_encoder = mono
            self.frames += 1
            self.nonzero_frames += bool(sample.left or sample.right)
            stamp, _ = self.clock.observe(sample.elapsed_us, mono, wall)
            if self.clock.frozen:
                self.publish_sample(stamp, sample)
            elif self.nonzero_frames:
                raise ProtocolError('wheel movement during startup baseline')
        if self.last_encoder is None and mono - self.started > 2.5:
            raise ProtocolError('no encoder frames after startup')
        if self.last_encoder is not None and mono - self.last_encoder > self.max_age:
            raise ProtocolError('encoder stream stale')
        if self.clock.frozen:
            if self.parser.discarded != self.discard_at_ready:
                raise ProtocolError('serial sync lost after startup')
        elif mono - self.started >= self.baseline:
            if self.frames < 30:
                raise ProtocolError('insufficient samples during encoder baseline')
            self.clock.freeze()
            self.discard_at_ready = self.parser.discarded
            self.get_logger().info(f'Encoder baseline ready ({self.frames} samples)')

    def publish_sample(self, stamp, sample):
        odom = Odometry()
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(round(stamp * 1e9), 10**9)
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = sample.x, sample.y
        odom.pose.pose.orientation.z = math.sin(sample.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(sample.yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = sample.vx, sample.wz
        for index in (0, 7, 14, 21, 28, 35):
            odom.pose.covariance[index] = odom.twist.covariance[index] = 1e6
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x, transform.transform.translation.y = sample.x, sample.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)
        self.odom.publish(odom)


def main():
    with Path(os.environ['STAGE2_BRIDGE_CONFIG']).open() as source:
        config = yaml.safe_load(source)['stage0_duplex_base_bridge']['ros__parameters']
    device = config['serial_device']
    ownership = subprocess.run(['fuser', device], capture_output=True)
    if ownership.returncode != 1 or ownership.stderr.strip():
        raise RuntimeError('serial occupied or ownership check failed')
    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    with serial.Serial(device, config['baudrate'], timeout=0, exclusive=True) as port:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = WheelOdom(port, config)
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            node.get_logger().info(
                f'Encoder frames={node.frames}, nonzero={node.nonzero_frames}, '
                f'clock correction={node.clock.correction_s * 1000:.3f}ms')
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
