"""Capture a bounded, receive-only post-reboot MCU health sample."""
import collections
import datetime
import json
from pathlib import Path
import subprocess


REMOTE = r'''
import collections, json, struct, subprocess, sys, time
sys.path.insert(0, '/root/navigation_validation/stage0')
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu
import serial

device = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
assert not subprocess.run(['fuser', device], capture_output=True).stdout.strip(), 'serial occupied'
parser, timed = Parser(), TimedImu()
counts, diagnostics, encoder, gaps = collections.Counter(), [], [], []
samples, fault, previous = [], None, None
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
            if ident == 10:
                row = struct.unpack('<hhBB', payload)
                encoder.append(row)
                if previous is not None and (row[2] - previous) % 256 != 1:
                    gaps.append([previous, row[2]])
                previous = row[2]

valid_dt = [sample.delta_us for sample in samples if sample.delta_us is not None]
print(json.dumps({
    'boot_id': open('/proc/sys/kernel/random/boot_id').read().strip(),
    'uptime_s': float(open('/proc/uptime').read().split()[0]),
    'seconds': time.monotonic() - started,
    'frame_counts': dict(counts),
    'imu_online': bool(diagnostics) and all(item[:2] == [56, 1] for item in diagnostics),
    'timed_samples': len(samples),
    'timing_fault': fault,
    'dt_us_min_max': [min(valid_dt), max(valid_dt)] if valid_dt else None,
    'encoder_frames': len(encoder),
    'encoder_nonzero_frames': sum(bool(row[0] or row[1]) for row in encoder),
    'encoder_sequence_gaps': gaps,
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
path = Path('.connection/logs') / f'{stamp}-reboot-readonly-probe.json'
path.write_text(json.dumps(data, indent=2), encoding='utf-8')
print(json.dumps({'evidence': str(path), **data}, ensure_ascii=False))
