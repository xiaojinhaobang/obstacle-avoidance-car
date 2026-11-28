#!/usr/bin/env python3
"""Isolated read-only IMU consumer using measured MCU time, never receipt dt."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct
import subprocess
import time
import serial
import yaml
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu, HostClock, YawIntegral


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--facts', required=True)
    p.add_argument('--output-prefix', required=True)
    p.add_argument('--seconds', type=float, default=180)
    p.add_argument('--baseline-seconds', type=float, default=5)
    p.add_argument('--ros', action='store_true', help='publish IMU only; no odom, TF or command endpoint')
    p.add_argument('--angle-only', action='store_true', help='monotonic-only manual angle diagnostic; no ROS timestamps/messages')
    a = p.parse_args()
    if a.angle_only and a.ros:
        p.error('--angle-only cannot publish ROS; remove --ros')
    assert 0 < a.seconds <= 180 and 0.5 <= a.baseline_seconds <= 30
    facts_bytes = Path(a.facts).read_bytes()
    f = yaml.safe_load(facts_bytes)
    c = f['stage0_candidate']
    node = pub = rclpy = None
    if a.ros:
        from robot_clock import wait_ready
        print(json.dumps({'state': 'WAITING_FOR_NTP_AND_STABLE_CLOCK'}), flush=True)
        wait_ready(timeout=90)
        import rclpy
        from sensor_msgs.msg import Imu
        rclpy.init(args=[])
        node = rclpy.create_node('stage0_timed_imu_reader')
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.count_publishers(f['topics']['imu']['live_topic']):
            node.destroy_node()
            rclpy.shutdown()
            raise RuntimeError('existing IMU publisher; refusing duplicate ownership')
        pub = node.create_publisher(Imu, f['topics']['imu']['live_topic'], 10)
    dev = f['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser', dev], capture_output=True).stdout.strip(), 'serial occupied'
    prefix = Path(a.output_prefix)
    stop = Path(str(prefix) + '-stop')
    assert not stop.exists(), 'use a new output prefix: stop marker already present'
    parser, decoder, clock, yaw = Parser(), TimedImu(), HostClock(), YawIntegral()
    baseline, samples, chunks, diagnostics, encoder = [], [], [], [], []
    fault = baseline_mean = armed = last_sample = None
    began = time.monotonic()
    last_report = 0
    max_arrival_gap = 0.0
    previous_arrival = None
    published = 0

    def current():
        return {'state': fault or ('READY_ZERO' if armed is not None else 'CHECKING_STATIC'),
                'fault': fault, 'angle_z_deg': math.degrees(yaw.angle),
                'baseline_z_deg_s': baseline_mean, 'samples': len(samples), 'published_imu': published,
                'max_host_arrival_gap_s': max_arrival_gap, 'max_mapped_age_s': clock.max_age_seen,
                'motor_commands_sent': False, 'tf_published': False}

    def save_current():
        temp = Path(str(prefix) + '-current.tmp')
        temp.write_text(json.dumps(current()))
        temp.replace(Path(str(prefix) + '-current.json'))

    try:
        with serial.Serial(dev, f['mcu_protocol']['baudrate_from_driver'], timeout=0.002, exclusive=True) as port:
            while True:
                now = time.monotonic()
                if stop.exists() or (armed is not None and now - armed >= a.seconds):
                    break
                received = port.read(port.in_waiting or 1)
                receive_mono, wall = time.monotonic(), time.time()
                if received:
                    chunks.append([wall, receive_mono, received.hex()])
                for ident, payload in parser.feed(received):
                    if ident == 9:
                        diagnostics.append([receive_mono, *payload])
                        if payload[0] != 0x38 or payload[1] != 1:
                            raise ProtocolError('IMU_IDENTITY_OR_STATUS_FAILED')
                    if ident == 10:
                        encoder.append([receive_mono, *struct.unpack('<hhBB', payload)])
                    sample = decoder.feed(ident, payload)
                    if sample is None:
                        continue
                    # Calendar time may step during boot. It is irrelevant to the
                    # no-ROS angle diagnostic, but ROS mode must keep its guard.
                    stamp, age = clock.observe(sample.elapsed_us, receive_mono,
                                               receive_mono if a.angle_only else wall)
                    if previous_arrival is not None:
                        max_arrival_gap = max(max_arrival_gap, receive_mono - previous_arrival)
                    previous_arrival = last_sample = receive_mono
                    rate = math.radians(sample.gyro[2] * c['gyro_range_dps'] / 32768) - c['gyro_bias_rad_s'][2]
                    if armed is None:
                        baseline.append(rate)
                    else:
                        yaw.update(sample, rate)
                    samples.append([wall, receive_mono, stamp, sample.elapsed_us, sample.delta_us,
                                    math.degrees(rate), math.degrees(yaw.angle), age, sample.sequence, sample.tick_us])
                    if pub is not None and armed is not None:
                        msg = Imu()
                        ns = round(stamp * 1e9)
                        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)
                        msg.header.frame_id = c['imu_frame']
                        g = [math.radians(x * c['gyro_range_dps'] / 32768) - b for x, b in zip(sample.gyro, c['gyro_bias_rad_s'])]
                        accel = [x * c['accel_range_g'] * 9.80665 / 32768 for x in sample.accel]
                        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
                        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
                        msg.orientation.w = 1.0
                        msg.orientation_covariance[0] = -1.0
                        msg.angular_velocity_covariance = c['imu_angular_covariance']
                        msg.linear_acceleration_covariance = c['imu_acceleration_covariance']
                        pub.publish(msg)
                        published += 1
                now = time.monotonic()
                if last_sample is None and now - began > 2:
                    raise ProtocolError('NO_IMU_TIME_METADATA: timed firmware required, no old-format fallback')
                if last_sample is not None and now - last_sample > 0.5:
                    raise ProtocolError('IMU_STREAM_STALE_OVER_500MS')
                if armed is None and now - began >= a.baseline_seconds:
                    if not decoder.seen_metadata:
                        raise ProtocolError('NO_IMU_TIME_METADATA: timed firmware required, no old-format fallback')
                    if len(baseline) < a.baseline_seconds * f['topics']['imu']['frequency_hz'] * 0.8 or not diagnostics:
                        raise ProtocolError('BASELINE_DATA_MISSING')
                    baseline_mean = math.degrees(statistics.mean(baseline))
                    if abs(baseline_mean) >= 0.02:
                        raise ProtocolError('STATIC_Z_BIAS_EXCEEDS_0_02_DEG_S')
                    if any(x[1] or x[2] for x in encoder):
                        raise ProtocolError('WHEEL_MOVEMENT_DURING_BASELINE')
                    clock.freeze()
                    armed = now
                    save_current()
                    print(json.dumps(current()), flush=True)
                if now - last_report > 1:
                    save_current()  # File only; no periodic SSH/stdout blocking in the receive loop.
                    last_report = now
                if node is not None:
                    rclpy.spin_once(node, timeout_sec=0)
    except ProtocolError as e:
        fault = str(e)
    finally:
        save_current()
        result = current()
        result.update(samples=samples, columns=['host_wall_s', 'host_mono_s', 'mapped_mono_stamp_s' if a.angle_only else 'mapped_ros_stamp_s', 'mcu_elapsed_us',
                      'mcu_delta_us', 'gyro_z_deg_s', 'angle_z_deg', 'mapped_age_s', 'sequence', 'mcu_tick_us'],
                      raw_chunks=chunks, diagnostics=diagnostics, encoder=encoder, discarded_bytes=parser.discarded,
                      mapping={'frozen_offset_mono_s': clock.offset, 'wall_minus_mono_s': clock.wall_offset,
                               'initial_transport_offset_unknown': True, 'clock_drift_compensation': False,
                               'timing_semantics': 'MCU I2C read-start mapped by host, not internal ADC sampling instant'},
                      angle_only=a.angle_only, ros_time_validation='not performed' if a.angle_only else 'clock guard enabled',
                      facts_sha256=hashlib.sha256(facts_bytes).hexdigest(), fusion_acceleration=False,
                      ekf_allowed=False, reference_angle_deg=None)
        Path(str(prefix) + '-result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(current()), flush=True)
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
    if fault:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
