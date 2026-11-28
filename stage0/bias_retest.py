#!/usr/bin/env python3
"""Read-only warm-up, disjoint bias estimate and ROS validation; no motor writes."""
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
    p.add_argument('--output-prefix', required=True)
    args = p.parse_args()
    facts_path = Path(args.facts).resolve()
    facts_bytes = facts_path.read_bytes()
    facts = yaml.safe_load(facts_bytes)
    prefix = Path(args.output_prefix).resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    dev = facts['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser', dev], capture_output=True).stdout.strip(), 'serial occupied'
    parser = Parser()
    gyro, accel, encoder, diag = [], [], [], []
    scale = math.radians(facts['stage0_candidate']['gyro_range_dps']) / 32768
    accel_scale = facts['stage0_candidate']['accel_range_g'] * 9.80665 / 32768
    began = time.monotonic()
    next_progress = 30
    print('WARMUP_START seconds=120', flush=True)
    with serial.Serial(dev, facts['mcu_protocol']['baudrate_from_driver'], timeout=0.02, exclusive=True) as port:
        while time.monotonic() - began < 150:
            for ident, data in parser.feed(port.read(port.in_waiting or 1)):
                elapsed = time.monotonic() - began
                if ident == 4:
                    gyro.append([elapsed, *[v * scale for v in struct.unpack('<hhh', data)]])
                elif ident == 3:
                    accel.append([elapsed, *[v * accel_scale for v in struct.unpack('<hhh', data)]])
                elif ident == 10:
                    encoder.append([elapsed, *struct.unpack('<hhBB', data)])
                elif ident == 9:
                    diag.append([elapsed, *data])
                elif ident == 11:
                    raise RuntimeError('MCU encoder overflow; abort bias estimation')
            if time.monotonic() - began >= next_progress:
                print('PROGRESS elapsed_s=' + str(next_progress), flush=True)
                next_progress += 30
    train = [x for x in gyro if 120 <= x[0] < 150]
    raw = {'gyro_rad_s': gyro, 'accel_m_s2': accel, 'encoder': encoder, 'diagnostics': diag,
           'discarded_bytes': parser.discarded}
    Path(str(prefix) + '-raw.json').write_text(json.dumps(raw))
    assert len(train) >= 30 * facts['topics']['imu']['frequency_hz'] * 0.8, 'insufficient training IMU samples'
    assert encoder and all(x[1] == 0 and x[2] == 0 for x in encoder), 'wheel movement: bias estimation invalid'
    assert diag and all(x[1] == 0x38 and x[2] == 1 for x in diag), 'IMU identity/status failure'
    assert all(0 < b[0] - a[0] < 5 / facts['topics']['imu']['frequency_hz'] for a, b in zip(train, train[1:])), 'training IMU receive timing invalid'
    bias = [statistics.mean(x[i] for x in train) for i in (1, 2, 3)]
    facts['stage0_candidate']['gyro_bias_rad_s'] = bias
    candidate = Path(str(prefix) + '-candidate-facts.yaml')
    candidate.write_text(yaml.safe_dump(facts, allow_unicode=True, sort_keys=False))
    estimate = {'training_window_s': [120, 150], 'training_samples': len(train),
                'bias_rad_s': bias, 'bias_deg_s': list(map(math.degrees, bias)),
                'block_means_deg_s': [[math.degrees(statistics.mean(x[i] for x in train if lo <= x[0] < lo + 5))
                                      for i in (1, 2, 3)] for lo in range(120, 150, 5)],
                'candidate_facts': str(candidate), 'original_facts_sha256': hashlib.sha256(facts_bytes).hexdigest(),
                'temperature_measured': False, 'active_bias_changed': False}
    Path(str(prefix) + '-estimate.json').write_text(json.dumps(estimate, indent=2))
    print('ESTIMATE ' + json.dumps(estimate), flush=True)
    folder = Path(__file__).resolve().parent
    reader_report = Path(str(prefix) + '-reader.json')
    imu_report = Path(str(prefix) + '-imu.json')
    print('INDEPENDENT_ROS_VALIDATION_START seconds=60', flush=True)
    with open(str(prefix) + '-reader.log', 'w') as rf, open(str(prefix) + '-imu.log', 'w') as vf:
        reader = subprocess.Popen(['python3', str(folder / 'reader.py'), '--facts', str(candidate),
                                   '--seconds', '65', '--report', str(reader_report)], stdout=rf, stderr=subprocess.STDOUT)
        try:
            time.sleep(3)
            validation = subprocess.run(['python3', str(folder / 'imu_validate.py'), '--facts', str(candidate),
                                         '--mode', 'stationary', '--seconds', '60', '--output', str(imu_report)],
                                        stdout=vf, stderr=subprocess.STDOUT, timeout=68)
            rc = reader.wait(timeout=10)
        finally:
            if reader.poll() is None:
                reader.terminate()
                reader.wait(timeout=5)
    assert rc == 0 and validation.returncode == 0, 'ROS acquisition failed; inspect logs'
    read = json.loads(reader_report.read_text())
    result = json.loads(imu_report.read_text())
    summary = {'estimate': estimate, 'reader_fault': read['fault'], 'odom_samples': read['increments'],
               'imu_messages': read['imu_frames'], 'imu_validation': result,
               'original_facts_unchanged': facts_path.read_bytes() == facts_bytes,
               'active_bias_changed': False, 'motor_commands_sent': False}
    Path(str(prefix) + '-summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    print('RESULT ' + json.dumps(summary, ensure_ascii=True), flush=True)


if __name__ == '__main__':
    main()
