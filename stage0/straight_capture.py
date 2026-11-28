"""Bounded straight-reference capture; no motion unless explicitly passed --run."""
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time

CPR = 1456
RADIUS_M = .0335
TARGET_M = .8
MAX_SECONDS = 20.
COMMAND_MM_S = 40
MAX_SPEED_M_S = .08
MAX_YAW_RAD = math.radians(6)


def frame(left, right):
    data = b''.join(bytes([255 if v >= 0 else 0]) + struct.pack('<H', abs(v))
                    for v in (left, right))
    return bytes([85, 1, 6]) + data + bytes([sum(data) & 255, 187])


class CaptureState:
    def __init__(self):
        self.previous = None
        self.counts = [0, 0]
        self.yaw = 0.

    @property
    def distance(self):
        return sum(self.counts) / 2 * (2 * math.pi * RADIUS_M / CPR)

    def encoder(self, payload, phase):
        left, right, seq, flags = struct.unpack('<hhBB', payload)
        ticks = flags & 127
        if not ticks:
            raise ValueError('ZERO_INTERVAL')
        if self.previous is not None:
            if flags & 128:
                raise ValueError('MCU_REBOOT')
            if (seq - self.previous) % 256 != 1:
                raise ValueError('ENCODER_SEQUENCE_GAP')
        self.previous = seq
        if phase == 'baseline' and (left or right):
            raise ValueError('MOVEMENT_DURING_BASELINE')
        if max(abs(left), abs(right)) * 2 * math.pi * RADIUS_M / CPR / (ticks * .005) > MAX_SPEED_M_S:
            raise ValueError('SPEED_OVER_0_08_MPS')
        if phase == 'motion' and (left < -2 or right < -2):
            raise ValueError('REVERSE_COUNTS_DURING_FORWARD')
        if phase != 'baseline':
            self.counts[0] += left
            self.counts[1] += right
        return left, right, seq, ticks

    def gyro(self, rate_rad_s, dt_us, phase):
        if phase != 'baseline' and dt_us is not None:
            self.yaw += rate_rad_s * dt_us * 1e-6
        if phase == 'motion' and abs(self.yaw) > MAX_YAW_RAD:
            raise ValueError('HEADING_DEVIATION_OVER_6_DEG')


ZERO = frame(0, 0)
GUARD = '''import os,sys,time,signal
signal.signal(signal.SIGHUP,signal.SIG_IGN)
fd=int(sys.argv[1]);deadline=float(sys.argv[2]);zero=bytes.fromhex(sys.argv[3])
time.sleep(max(0,deadline-time.monotonic()))
for i in range(20):
 os.write(fd,zero);time.sleep(.02)
os.close(fd)
'''


def guard_process(fd, deadline):
    return subprocess.Popen([sys.executable, '-c', GUARD, str(fd), str(deadline), ZERO.hex()],
                            pass_fds=(fd,), start_new_session=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    if sys.argv[1:] != ['--run']:
        raise SystemExit('Explicit --run required; use test_straight_capture.py for offline checks.')
    import serial
    import yaml
    sys.path.insert(0, '/root/navigation_validation/stage0')
    from protocol import Parser
    from timed_protocol import TimedImu

    root = Path('/root/navigation_validation')
    facts = yaml.safe_load((root / 'stage0/timed_candidate_facts.yaml').read_bytes())
    c = facts['stage0_candidate']
    assert (c['encoder_ticks_per_revolution_initial'], c['left_radius_m'], c['right_radius_m'], c['track_m']) == (CPR, RADIUS_M, RADIUS_M, .11)
    dev = facts['mcu_protocol']['stable_link']
    assert not subprocess.run(['fuser', dev], capture_output=True).stdout.strip(), 'serial occupied'
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    parser, decoder, state = Parser(), TimedImu(), CaptureState()
    rows, writes, baseline_rates = [], [], []
    last_encoder = last_imu = None
    diagnostics = []
    prefix = root / 'logs' / ('ground-straight-' + str(time.time_ns()))
    prefix.parent.mkdir(exist_ok=True)
    stop_file = Path(str(prefix) + '-stop')
    fault, reason, guard, commanded = None, 'NOT_STARTED', None, False
    guard_cancelled = False

    def send(port, data, label):
        if port.write(data) != len(data):
            raise RuntimeError('SHORT_SERIAL_WRITE')
        writes.append([time.monotonic(), label, data.hex()])

    def read_once(port, phase):
        nonlocal last_encoder, last_imu
        for ident, data in parser.feed(port.read(port.in_waiting or 1)):
            now = time.monotonic()
            if ident == 9:
                diagnostics.append(list(data))
                if data[0] != 56 or data[1] != 1:
                    raise ValueError('IMU_OFFLINE')
            sample = decoder.feed(ident, data)
            if sample is not None:
                last_imu = now
                rate = math.radians(sample.gyro[2] * c['gyro_range_dps'] / 32768) - c['gyro_bias_rad_s'][2]
                if phase == 'baseline':
                    baseline_rates.append(rate)
                state.gyro(rate, sample.delta_us, phase)
            if ident == 10:
                values = state.encoder(data, phase)
                last_encoder = now
                rows.append([now, phase, *values])
        now = time.monotonic()
        if last_encoder is not None and now - last_encoder > .25:
            raise ValueError('ENCODER_STALE')
        if last_imu is not None and now - last_imu > .25:
            raise ValueError('IMU_STALE')

    with serial.Serial(dev, 115200, timeout=.01, write_timeout=.1, exclusive=True) as port:
        try:
            send(port, ZERO, 'initial_zero')
            began = time.monotonic()
            while time.monotonic() - began < 2:
                read_once(port, 'baseline')
            assert len(rows) >= 30 and len(baseline_rates) >= 150 and diagnostics, 'BASELINE_MISSING'
            assert abs(sum(baseline_rates) / len(baseline_rates)) < math.radians(.02), 'BASELINE_Z_BIAS_OVER_0_02_DEG_S'
            assert time.monotonic() - last_encoder < .15 and time.monotonic() - last_imu < .15, 'BASELINE_STALE'
            deadline = time.monotonic() + MAX_SECONDS
            guard = guard_process(port.fileno(), deadline)
            assert guard.poll() is None, 'STOP_GUARD_FAILED'
            send(port, frame(COMMAND_MM_S, COMMAND_MM_S), 'single_forward_command')
            commanded = True
            while time.monotonic() < deadline and state.distance < TARGET_M and not stop_file.exists():
                read_once(port, 'motion')
            reason = 'OPERATOR_STOP_FILE' if stop_file.exists() else ('DISTANCE_TARGET' if state.distance >= TARGET_M else 'TIME_LIMIT')
        except Exception as exc:
            fault, reason = type(exc).__name__ + ': ' + str(exc), 'FAULT'
        finally:
            end, next_zero = time.monotonic() + 2, 0
            while time.monotonic() < end:
                if time.monotonic() >= next_zero:
                    try:
                        send(port, ZERO, 'stop_zero')
                    except Exception as exc:
                        fault = fault or 'STOP_WRITE_FAILED: ' + str(exc)
                    next_zero = time.monotonic() + .04
                try:
                    read_once(port, 'stopping')
                except Exception as exc:
                    fault = fault or str(exc)
            settled = [r for r in rows if r[0] >= time.monotonic() - .5]
            settled_zero = len(settled) >= 5 and all(r[2] == r[3] == 0 for r in settled)
            if guard is not None and guard.poll() is None and settled_zero:
                guard.terminate()  # Zero already sent and encoder standstill observed.
                guard_cancelled = True
            if guard is not None:
                try:
                    guard.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    fault = fault or 'STOP_GUARD_REMAINS_ARMED'
    result = {'fault': fault, 'stop_reason': reason, 'motion_sent': commanded,
              'command_mps': COMMAND_MM_S / 1000, 'max_motion_s': MAX_SECONDS,
              'nominal_target_m': TARGET_M, 'encoder_nominal_distance_m': state.distance,
              'net_counts': state.counts, 'imu_yaw_deg': math.degrees(state.yaw),
              'settled_zero': settled_zero, 'serial_closed': True,
              'independent_guard_exit': guard.returncode if guard else None,
              'guard_cancelled_after_observed_stop': guard_cancelled,
              'discarded_bytes': parser.discarded, 'output_prefix': str(prefix),
              'stop_file': str(stop_file), 'rows': rows, 'writes': writes,
              'trace': [[r[0], r[2], r[3]] for r in rows if r[1] != 'baseline'],
              'independent_measured_distance_m': None, 'geometry_calibrated': False}
    Path(str(prefix) + '-result.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k not in ('rows', 'writes', 'trace')}))


if __name__ == '__main__':
    main()
