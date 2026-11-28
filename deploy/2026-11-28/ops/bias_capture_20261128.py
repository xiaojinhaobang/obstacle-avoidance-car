#!/usr/bin/env python3
"""Read-only stationary Z-gyro bias capture (no bridge, no motion path).

Mirrors square-bias-Y5SuGC/estimate.py, but reads the config the mapping
stack actually uses and only *reports* the bias; it writes no command and
opens no ROS node.
"""
import json
import math
import statistics
import struct
import subprocess
import sys
import time
from pathlib import Path

import serial
import yaml
from protocol import Parser
from timed_protocol import TimedImu

BASE_CFG = Path('/home/sunrise/short08-PsSgVm/today-bias-20261127.yaml')
DURATION_S = 40.0

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)

cfg = yaml.safe_load(BASE_CFG.read_text())
params = cfg['stage0_duplex_base_bridge']['ros__parameters']
device = params['serial_device']
baudrate = params['baudrate']
gyro_range = params['gyro_range_dps']

owner = subprocess.run(['fuser', device], capture_output=True, text=True)
if owner.returncode != 1 or owner.stderr.strip():
    raise SystemExit('serial port busy: rc=%r %r' % (owner.returncode, owner.stderr))

parser = Parser()
imu = TimedImu()
samples = []
wheel_frames = diagnostics = 0

with serial.Serial(device, baudrate, timeout=.02, exclusive=True) as port:
    start = time.monotonic()
    while time.monotonic() - start < DURATION_S:
        for kind, payload in parser.feed(port.read(port.in_waiting or 1)):
            if kind == 10:
                left, right = struct.unpack_from('<hh', payload)
                if left or right:
                    raise SystemExit('encoder movement during stationary capture')
                wheel_frames += 1
            elif kind == 9:
                if payload[:2] != bytes([56, 1]):
                    raise SystemExit('unhealthy IMU diagnostic')
                diagnostics += 1
            elif kind == 11:
                raise SystemExit('encoder overflow')
            sample = imu.feed(kind, payload)
            if sample is not None:
                samples.append((time.monotonic() - start,
                                sample.gyro[2] * gyro_range / 32768))

first = [z for t, z in samples if 5 <= t < 20]
second = [z for t, z in samples if 20 <= t < DURATION_S]
if min(len(first), len(second)) < 1000 or wheel_frames < 500 or diagnostics < 20:
    raise SystemExit('insufficient stationary telemetry: %d/%d wheel=%d diag=%d'
                     % (len(first), len(second), wheel_frames, diagnostics))

bias = statistics.mean(first)
test = statistics.mean(second)
blocks = [statistics.mean(z for t, z in samples if lo <= t < lo + 5) - bias
          for lo in range(20, int(DURATION_S), 5)]
report = {
    'z_bias_dps': bias,
    'z_bias_rad_s': math.radians(bias),
    'configured_z_bias_rad_s': params['gyro_bias_rad_s'][2],
    'configured_z_bias_dps': math.degrees(params['gyro_bias_rad_s'][2]),
    'delta_from_configured_dps': bias - math.degrees(params['gyro_bias_rad_s'][2]),
    'independent_mean_residual_dps': test - bias,
    'independent_5s_block_residual_dps': blocks,
    'sample_counts': [len(first), len(second)],
    'zero_encoder_frames': wheel_frames,
    'diagnostics': diagnostics,
    'duration_s': DURATION_S,
}
(out / 'bias_capture.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report), flush=True)
if max([abs(test - bias)] + [abs(b) for b in blocks]) >= .02:
    raise SystemExit('bias not stable within 0.02 dps across capture windows')
