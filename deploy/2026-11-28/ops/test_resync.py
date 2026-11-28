"""Offline check: parser/encoder/IMU tolerate corrupt or lost frames."""
import struct
import sys

sys.path.insert(0, r'C:\Users\金洲毅\Documents\ChatGPT\ros小车\stage0')
import protocol
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu
from encoder_velocity import EncoderVelocity


def frame(ident, payload):
    assert len(payload) == 6
    return bytes([0x55, ident, 6]) + payload + bytes([sum(payload) % 256, 0xBB])


def enc_payload(left, right, seq, ticks=1, boot=False):
    flags = (ticks & 0x7F) | (0x80 if boot else 0)
    return struct.pack('<hhBB', left, right, seq, flags)


def enc(left, right, seq, ticks=1, boot=False):
    return frame(10, enc_payload(left, right, seq, ticks, boot))


ok = True

# 1) parser resyncs after a corrupted byte burst and keeps the following frames
p = Parser()
stream = enc(1, 1, 1) + b'\x00\x11\x22\x33\x44' + enc(1, 1, 2) + enc(1, 1, 3)
frames = p.feed(stream)
print('parser frames:', len(frames), 'discarded:', p.discarded)
ok &= len(frames) == 3 and p.discarded == 5

# 2) encoder: normal frames, then a seq gap (lost frame), then a bogus delta
ev = EncoderVelocity(0.0335, 0.0335, 0.11, 1456)
good = 0
skipped = 0
for seq, (l, r) in [(1, (1, 1)), (2, (1, 1)), (4, (1, 1)),      # gap 2->4
                    (5, (30000, 30000)),                        # implausible
                    (6, (1, 1))]:
    try:
        s = ev.update(enc_payload(l, r, seq), integrate=True)
    except ProtocolError as exc:
        print('UNEXPECTED encoder fault:', exc)
        ok = False
        break
    if s is None:
        skipped += 1
    else:
        good += 1
print('encoder good:', good, 'dropped:', skipped, 'gaps:', ev.gaps,
      'failed:', ev.failed)
ok &= (good == 4 and skipped == 1 and ev.gaps == 1 and not ev.failed)

# 3) encoder: a large gap must still be fatal
ev2 = EncoderVelocity(0.0335, 0.0335, 0.11, 1456)
ev2.update(enc_payload(1, 1, 1))
try:
    ev2.update(enc_payload(1, 1, 40), integrate=True)
    print('UNEXPECTED: large gap accepted')
    ok = False
except ProtocolError as exc:
    print('large gap still fatal:', exc)
    ok &= ev2.failed

# 4) IMU + HostClock: a gap must not emit a non-increasing stamp
from timed_protocol import HostClock

imu = TimedImu()
clock = HostClock(max_age_s=5.0)
meta = lambda seq: frame(0x0C, struct.pack('<IH', seq * 5000, seq & 0x7FFF))
accel = frame(3, struct.pack('<hhh', 1, 2, 3))
gyro = frame(4, struct.pack('<hhh', 4, 5, 6))
stamps = []
mono = 0.0
wall = 1000.0
samples = 0
try:
    for seq in (1, 2, 3, 4, 5):
        mono += 0.005
        for f in (meta(seq), accel, gyro):
            s = imu.feed(f[1], f[3:9])
            if f[1] == 4:
                print('  seq', seq, 'sample', s is not None, 'skipped', imu.skipped)
            if s is not None:
                stamps.append(clock.observe(s.elapsed_us, mono, wall + mono)[0])
                samples += 1
        if seq == 3:
            clock.freeze()
    mono += 0.005
    for f in (meta(7), accel, gyro):      # seq 6 lost -> group must be dropped
        s = imu.feed(f[1], f[3:9])
        print('  seq7 ident', f[1], 'sample', s is not None,
              'pending', imu.pending is not None, 'accel', imu.accel is not None,
              'drop', imu.drop_group, 'skipped', imu.skipped)
        if s is not None:
            # Expected: the group itself is valid; dt spans the lost frames.
            stamps.append(clock.observe(s.elapsed_us, mono, wall + mono)[0])
            samples += 1
    mono += 0.005
    for f in (meta(8), accel, gyro):      # next good group spans the hole
        s = imu.feed(f[1], f[3:9])
        print('  seq8 ident', f[1], 'sample', s is not None,
              'pending', imu.pending is not None, 'accel', imu.accel is not None,
              'drop', imu.drop_group, 'skipped', imu.skipped)
        if s is not None:
            stamps.append(clock.observe(s.elapsed_us, mono, wall + mono)[0])
            samples += 1
except ProtocolError as exc:
    print('UNEXPECTED imu/clock fault:', exc)
    ok = False
monotonic = all(b > a for a, b in zip(stamps, stamps[1:]))
print('imu samples:', samples, 'dropped:', imu.skipped, 'gaps:', imu.gaps,
      'stamps monotonic:', monotonic, 'failed:', imu.failed)
ok &= (samples == 7 and imu.gaps >= 1 and imu.skipped == 0
       and monotonic and not imu.failed)

print('RESULT:', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
