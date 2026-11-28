#!/usr/bin/env python3
"""Read-only static pose sample. Pose names describe operator actions, not proven axes."""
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
from protocol import Parser


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--facts', required=True)
    p.add_argument('--pose', choices=['level', 'nose_up', 'left_up'], required=True)
    p.add_argument('--report', required=True)
    args = p.parse_args()
    source = Path(args.facts).read_bytes()
    f = yaml.safe_load(source)
    c = f['stage0_candidate']
    port = f['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser', port], capture_output=True).stdout.strip(), 'serial occupied'
    parser = Parser()
    accel, gyro, diagnostics, encoder = [], [], [], []
    start = time.monotonic()
    with serial.Serial(port, f['mcu_protocol']['baudrate_from_driver'], timeout=0.02, exclusive=True) as s:
        while time.monotonic() - start < 5:
            for ident, data in parser.feed(s.read(s.in_waiting or 1)):
                stamp, elapsed = time.time(), time.monotonic() - start
                if ident == 3:
                    accel.append([stamp, elapsed, *[x * c['accel_range_g'] * 9.80665 / 32768 for x in struct.unpack('<hhh', data)]])
                elif ident == 4:
                    gyro.append([stamp, elapsed, *[math.radians(x * c['gyro_range_dps'] / 32768) - b for x, b in zip(struct.unpack('<hhh', data), c['gyro_bias_rad_s'])]])
                elif ident == 9:
                    diagnostics.append([stamp, *data])
                elif ident == 10:
                    encoder.append([stamp, *struct.unpack('<hhBB', data)])
                elif ident == 11:
                    raise RuntimeError('MCU encoder overflow')
    assert len(accel) >= 5 * f['topics']['imu']['frequency_hz'] * 0.8, 'acceleration data missing'
    assert len(gyro) >= 5 * f['topics']['imu']['frequency_hz'] * 0.8, 'gyro data missing'
    assert diagnostics and all(x[1] == 0x38 and x[2] == 1 for x in diagnostics), 'IMU identity/status failure'
    mean = [statistics.mean(x[i] for x in accel) for i in (2, 3, 4)]
    result = {'operator_pose': args.pose, 'seconds': 5, 'imu_frame': c['imu_frame'],
              'facts_sha256': hashlib.sha256(source).hexdigest(), 'accel_mean_m_s2': mean,
              'accel_std_m_s2': [statistics.pstdev(x[i] for x in accel) for i in (2, 3, 4)],
              'gyro_mean_deg_s': [math.degrees(statistics.mean(x[i] for x in gyro)) for i in (2, 3, 4)],
              'accel_samples': accel, 'gyro_samples': gyro, 'diagnostics': diagnostics, 'encoder': encoder,
              'discarded_bytes': parser.discarded, 'timestamp_semantics': 'host receive time',
              'motor_commands_sent': False, 'tf_published': False, 'axis_verdict': 'pending independent poses'}
    Path(args.report).write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if not k.endswith('_samples') and k not in ('encoder', 'diagnostics')}))


if __name__ == '__main__':
    main()
