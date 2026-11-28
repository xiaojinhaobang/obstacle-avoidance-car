#!/usr/bin/env python3
"""Bounded, read-only manual-yaw observer. Never publishes TF or motor commands."""
import argparse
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
    p.add_argument('--seconds', type=float, default=180)
    a = p.parse_args()
    assert 10 <= a.seconds <= 180, 'bounded observation window required'
    f = yaml.safe_load(Path(a.facts).read_bytes())
    c = f['stage0_candidate']
    prefix = Path(a.output_prefix)
    stop_file = Path(str(prefix) + '-stop')
    assert not stop_file.exists(), 'stop marker exists; use a new output prefix'
    dev = f['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser', dev], capture_output=True).stdout.strip(), 'serial occupied'
    parser = Parser()
    began = time.monotonic()
    baseline, samples, encoder, diagnostics = [], [], [], []
    raw_chunks, received_frames = [], []
    angle = 0.0
    previous = armed = last_gyro = None
    fault = None
    baseline_mean = None
    last_report = 0

    def state(now):
        return {'state': fault or ('READY_ZERO' if armed is not None else 'CHECKING_STATIC'),
                'angle_z_deg': math.degrees(angle), 'baseline_z_deg_s': baseline_mean,
                'gyro_z_deg_s': samples[-1][2] if samples else None,
                'armed_elapsed_s': now - armed if armed is not None else None,
                'samples': len(samples), 'fault': fault, 'motor_commands_sent': False}

    def save_state(now):
        data = state(now)
        temp = Path(str(prefix) + '-current.tmp')
        temp.write_text(json.dumps(data))
        temp.replace(Path(str(prefix) + '-current.json'))
        print(json.dumps(data), flush=True)

    with serial.Serial(dev, f['mcu_protocol']['baudrate_from_driver'], timeout=0.002, exclusive=True) as s:
        while True:
            now = time.monotonic()
            if stop_file.exists() or (armed is not None and now - armed >= a.seconds):
                break
            received = s.read(s.in_waiting or 1)
            if received:
                raw_chunks.append([time.time(), time.monotonic(), received.hex()])
            for ident, data in parser.feed(received):
                now = time.monotonic()
                received_frames.append([now, ident, data.hex(), parser.discarded])
                if ident == 9:
                    diagnostics.append([now, *data])
                    if data[0] != 0x38 or data[1] != 1:
                        fault = fault or 'IMU_IDENTITY_OR_STATUS_FAILED'
                elif ident == 10:
                    encoder.append([now, *struct.unpack('<hhBB', data)])
                elif ident == 4:
                    z = math.radians(struct.unpack('<hhh', data)[2] * c['gyro_range_dps'] / 32768) - c['gyro_bias_rad_s'][2]
                    last_gyro = now
                    samples.append([time.time(), now, math.degrees(z)])
                    if armed is None:
                        baseline.append(z)
                    elif previous is not None and fault is None:
                        dt = now - previous[0]
                        if not 0 < dt < 0.05:
                            fault = 'IMU_RECEIVE_GAP_DURING_TURN'
                        else:
                            angle += (previous[1] + z) * 0.5 * dt
                    previous = now, z
                elif ident == 11:
                    fault = fault or 'MCU_ENCODER_OVERFLOW'
            if armed is None and now - began >= 5:
                if len(baseline) < 5 * f['topics']['imu']['frequency_hz'] * 0.8 or not diagnostics:
                    fault = fault or 'BASELINE_DATA_MISSING'
                else:
                    baseline_mean = math.degrees(statistics.mean(baseline))
                    if abs(baseline_mean) >= 0.02:
                        fault = fault or 'STATIC_Z_BIAS_EXCEEDS_0_02_DEG_S'
                    if any(x[1] or x[2] for x in encoder):
                        fault = fault or 'WHEEL_MOVEMENT_DURING_BASELINE'
                if fault is None:
                    armed = now
                    angle = 0.0
            if now - began > 2 and (last_gyro is None or now - last_gyro > 0.5):
                fault = fault or 'IMU_STREAM_STALE'
            if now - last_report >= 1:
                save_state(now)
                last_report = now
            if fault:
                break
    save_state(time.monotonic())
    result = state(time.monotonic())
    result.update(samples=samples, sample_columns=['host_wall_time_s', 'host_monotonic_s', 'gyro_z_deg_s'],
                  diagnostics=diagnostics, encoder=encoder, discarded_bytes=parser.discarded,
                  raw_chunks=raw_chunks, received_frames=received_frames,
                  bias_rad_s=c['gyro_bias_rad_s'][2], facts_path=a.facts,
                  timestamp_semantics='host receive time; hardware acquisition accuracy unverified',
                  reference_angle_deg=None, angle_scale_verdict='pending independent operator reference')
    Path(str(prefix) + '-result.json').write_text(json.dumps(result, indent=2))
    if fault:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
