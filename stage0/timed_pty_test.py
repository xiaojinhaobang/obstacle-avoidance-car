"""Run on the board with ROS sourced. Uses PTY only, never robot serial."""
import json
import math
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import tempfile
import threading
import time
import tty
import yaml
import rclpy
from sensor_msgs.msg import Imu


def frame(ident, data):
    return bytes([85, ident, 6]) + data + bytes([sum(data) % 256, 187])


def run_case(case, facts_path):
    folder = Path(tempfile.mkdtemp(prefix='timed-imu-pty-'))
    f = yaml.safe_load(Path(facts_path).read_bytes())
    master, slave = pty.openpty()
    tty.setraw(slave)
    f['mcu_protocol']['stable_link'] = os.ttyname(slave)
    os.close(slave)
    facts = folder / 'facts.yaml'
    facts.write_text(yaml.safe_dump(f))
    prefix = folder / 'observer'
    c = f['stage0_candidate']
    base = [round(b * 32768 / math.radians(c['gyro_range_dps'])) for b in c['gyro_bias_rad_s']]
    stop = threading.Event()
    written = bytearray()
    node = rclpy.create_node('timed_pty_' + case)
    messages = []
    sub = node.create_subscription(Imu, f['topics']['imu']['live_topic'], messages.append, 1000)

    def sender():
        started = next_send = time.monotonic()
        index = 0
        ready_at = None
        injected = False
        held = bytearray()
        while not stop.is_set():
            now = time.monotonic()
            current = Path(str(prefix) + '-current.json')
            if ready_at is None and current.exists():
                if json.loads(current.read_text())['state'] == 'READY_ZERO':
                    ready_at = now
            after_ready = now - ready_at if ready_at is not None else -1
            if now >= next_send:
                tick, seq = index * 10000, index % 32768
                boot = index == 0
                if case == 'reboot' and after_ready > .3 and not injected:
                    tick, seq, boot = 1000, 0, True
                    injected = True
                gyro = base.copy()
                if ready_at is not None:
                    gyro[2] += round(30 * 32768 / c['gyro_range_dps'])
                block = bytearray()
                if case != 'old':
                    block += frame(12, struct.pack('<IH', tick, seq | (32768 if boot else 0)))
                block += frame(3, struct.pack('<hhh', 0, 0, 16384))
                block += frame(4, struct.pack('<hhh', *gyro))
                if index % 5 == 0:
                    block += frame(10, struct.pack('<hhBB', 0, 0, (index // 5) % 256, 10))
                if index % 20 == 0:
                    block += frame(9, bytes([56, 1, 104, 0, 72, 104]))
                discard = case == 'drop' and after_ready > .3 and not injected
                if discard:
                    injected = True
                try:
                    if case == 'delay' and .3 < after_ready < .453:
                        held.extend(block)
                    elif case == 'stale' and after_ready > .3:
                        pass
                    elif not discard:
                        if held:
                            os.write(master, held)
                            held.clear()
                        os.write(master, block)
                except OSError:
                    pass  # PTY slave not opened yet; attach is explicitly mid-stream.
                index += 1
                next_send += .01
            try:
                readable, _, _ = select.select([master], [], [], .001)
                if readable:
                    written.extend(os.read(master, 4096))
            except OSError:
                time.sleep(.001)

    thread = threading.Thread(target=sender)
    thread.start()
    output = (folder / 'console.log').open('w')
    process = subprocess.Popen(['python3', str(Path(__file__).with_name('timed_yaw_observe.py')),
                                '--facts', str(facts), '--output-prefix', str(prefix), '--seconds', '2',
                                '--baseline-seconds', '1', '--ros'], stdout=output, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + 12
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
        assert process.poll() is not None, 'fixture timeout'
        until = time.monotonic() + .15
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.01)
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
        stop.set()
        thread.join()
        output.close()
        os.close(master)
        node.destroy_node()
    result_path = Path(str(prefix) + '-result.json')
    assert result_path.exists(), (folder / 'console.log').read_text()
    result = json.loads(result_path.read_text())
    assert len(written) == 0, 'observer wrote serial bytes'
    expected = {'drop': 'IMU_SEQUENCE_GAP', 'reboot': 'MCU_REBOOT',
                'stale': 'IMU_STREAM_STALE_OVER_500MS',
                'old': 'NO_IMU_TIME_METADATA: timed firmware required, no old-format fallback'}
    if case in ('normal', 'delay'):
        assert process.returncode == 0 and result['fault'] is None, result
        assert 57 < result['angle_z_deg'] < 62, result['angle_z_deg']
        assert len(messages) > 120, len(messages)
        stamps = [x.header.stamp.sec + x.header.stamp.nanosec * 1e-9 for x in messages]
        assert all(abs(b-a-.01) < 5e-7 for a,b in zip(stamps,stamps[1:])), 'ROS stamps did not preserve MCU intervals'
        assert all(x.header.frame_id == c['imu_frame'] for x in messages)
        assert messages[-1].angular_velocity_covariance[0] > 1e-9
        if case == 'delay':
            assert result['max_host_arrival_gap_s'] > .14, result['max_host_arrival_gap_s']
    else:
        assert result['fault'] == expected[case], result['fault']
        assert process.returncode == 2
    return {'case': case, 'passed': True, 'fault': result['fault'], 'angle_z_deg': result['angle_z_deg'],
            'ros_messages': len(messages), 'max_arrival_gap_s': result['max_host_arrival_gap_s'],
            'max_mapped_age_s': result['max_mapped_age_s'], 'serial_bytes_written': len(written),
            'real_hardware_accessed': False, 'evidence_folder': str(folder)}


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument('--facts', required=True)
    p.add_argument('--report', required=True)
    a = p.parse_args()
    rclpy.init()
    results = []
    try:
        for name in ('normal', 'delay', 'drop', 'reboot', 'stale', 'old'):
            results.append(run_case(name, a.facts))
            print(json.dumps(results[-1]), flush=True)
            Path(a.report).write_text(json.dumps(results, indent=2))
    finally:
        rclpy.shutdown()
