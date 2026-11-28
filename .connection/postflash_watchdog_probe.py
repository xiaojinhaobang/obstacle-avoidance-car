"""Receive-only verification for the flashed watchdog firmware."""
import datetime
import json
from pathlib import Path
import subprocess


REMOTE = r'''
import collections, json, math, statistics, struct, subprocess, sys, time
sys.path.insert(0, '/root/navigation_validation/stage0')
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu
import serial

device = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
assert not subprocess.run(['fuser', device], capture_output=True).stdout.strip(), 'serial occupied'
parser, timed = Parser(), TimedImu()
counts, statuses, diagnostics, encoder = collections.Counter(), [], [], []
samples, fault = [], None
started = time.monotonic()
with serial.Serial(device, 115200, timeout=.02, exclusive=True) as port:
    while time.monotonic() - started < 6.0:
        for ident, payload in parser.feed(port.read(port.in_waiting or 1)):
            counts[hex(ident)] += 1
            try:
                sample = timed.feed(ident, payload)
                if sample is not None:
                    samples.append(sample)
            except ProtocolError as exc:
                fault = fault or str(exc)
            if ident == 9:
                diagnostics.append(list(payload))
            elif ident == 10:
                encoder.append(struct.unpack('<hhBB', payload))
            elif ident == 13:
                statuses.append(struct.unpack('<HHBB', payload))

valid_dt = [sample.delta_us for sample in samples if sample.delta_us is not None]
gyro_z_deg_s = [math.degrees(math.radians(sample.gyro[2] * 500.0 / 32768.0) - 0.003700458737205)
                for sample in samples]
status_valid = bool(statuses) and all(state in (0, 1, 2) and age <= 65535
                                      for _count, age, state, _reason in statuses)
default_disarmed = bool(statuses) and all(state == 0 for _count, _age, state, _reason in statuses)
print(json.dumps({
    'boot_id': open('/proc/sys/kernel/random/boot_id').read().strip(),
    'uptime_s': float(open('/proc/uptime').read().split()[0]),
    'seconds': time.monotonic() - started,
    'frame_counts': dict(counts),
    'control_status_rows': [dict(accepted_count=row[0], age_ms=row[1], state=row[2], reason=row[3]) for row in statuses],
    'control_status_valid': status_valid,
    'default_disarmed': default_disarmed,
    'imu_online': bool(diagnostics) and all(item[:2] == [56, 1] for item in diagnostics),
    'timed_samples': len(samples),
    'timing_fault': fault,
    'gyro_z_mean_deg_s': statistics.mean(gyro_z_deg_s) if gyro_z_deg_s else None,
    'gyro_z_rms_deg_s': math.sqrt(statistics.mean(value * value for value in gyro_z_deg_s)) if gyro_z_deg_s else None,
    'dt_us_min_max': [min(valid_dt), max(valid_dt)] if valid_dt else None,
    'encoder_frames': len(encoder),
    'encoder_nonzero_frames': sum(bool(row[0] or row[1]) for row in encoder),
    'discarded_bytes': parser.discarded,
    'motor_commands_sent': False,
    'serial_closed': True,
}))
'''


result = subprocess.run(
    ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', 'rdkx5', 'sudo -n python3 -'],
    input=REMOTE, text=True, encoding='utf-8', capture_output=True, timeout=30,
)
if result.returncode:
    raise SystemExit(result.stderr)

data = json.loads(result.stdout)
stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
path = Path('.connection/logs') / f'{stamp}-postflash-watchdog-probe.json'
path.write_text(json.dumps(data, indent=2), encoding='utf-8')
print(json.dumps({'evidence': str(path), **data}, ensure_ascii=False))
