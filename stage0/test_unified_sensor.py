import math
import struct
import unittest
from pathlib import Path
import yaml
from protocol import ProtocolError
from encoder_velocity import EncoderVelocity
from unified_sensor_core import UnifiedCore


def wire(ident, payload):
    return bytes([85, ident, 6]) + payload + bytes([sum(payload) & 255, 187])


def encoder(seq, left=0, right=0, ticks=10, boot=False):
    return struct.pack('<hhBB', left, right, seq % 256, ticks | (128 if boot else 0))


def packet(i, moving=False):
    out = wire(12, struct.pack('<IH', i * 10000, i % 32768))
    out += wire(3, struct.pack('<hhh', 0, 0, 16384))
    out += wire(4, struct.pack('<hhh', 0, 0, 0))
    if i % 5 == 0:
        out += wire(10, encoder(i // 5, 10 if moving else 0, 10 if moving else 0))
    if i % 100 == 0:
        out += wire(9, bytes([56, 1, 104, 0, 72, 104]))
    return out


def ready_core():
    c = yaml.safe_load(Path(__file__).with_name('sensor_interfaces.yaml').read_text())['stage0_unified_sensor_reader']['ros__parameters']
    c['gyro_bias_rad_s'] = [0., 0., 0.]
    s = UnifiedCore(c, 0., 1700000000.)
    for i in range(351):
        s.feed(packet(i), i * .01, 1700000000. + i * .01)
    assert s.ready
    return s


class EncoderTests(unittest.TestCase):
    def make(self):
        return EncoderVelocity(.0335, .0335, .11, 1456)

    def test_dt_is_mcu_interval_and_pose_uses_same_increment(self):
        s = self.make()
        s.update(encoder(0, 100, 100))
        self.assertEqual(s.x, 0)
        r = s.update(encoder(1, 100, 100), True)
        self.assertAlmostEqual(r.dt, .05)
        self.assertAlmostEqual(r.vx, 100 * math.pi * .067 / 1456 / .05)
        self.assertAlmostEqual(r.x, r.vx * r.dt)

    def test_turn_arc(self):
        s = self.make()
        s.update(encoder(0))
        r = s.update(encoder(1, 0, 100), True)
        self.assertAlmostEqual(r.x, .055 * math.sin(r.yaw))
        self.assertAlmostEqual(r.y, .055 * (1 - math.cos(r.yaw)))

    def test_wrap_and_gap_latch(self):
        s = self.make()
        s.update(encoder(255))
        s.update(encoder(0))
        with self.assertRaisesRegex(ProtocolError, 'SEQUENCE'):
            s.update(encoder(2))
        with self.assertRaisesRegex(ProtocolError, 'LATCHED'):
            s.update(encoder(1))

    def test_reboot_and_invalid_interval(self):
        for data in [encoder(1, boot=True), encoder(1, ticks=0), encoder(1, ticks=100)]:
            s = self.make()
            s.update(encoder(0))
            with self.assertRaises(ProtocolError):
                s.update(data)


class UnifiedTests(unittest.TestCase):
    def test_positive_control_both_outputs_ready(self):
        s = ready_core()
        self.assertGreater(s.published['encoder'], 0)
        self.assertGreater(s.published['imu'], 0)
        self.assertIsNone(s.fault)

    def test_batch_arrival_does_not_change_speed(self):
        normal, batched = ready_core(), ready_core()
        a, b, blob = [], [], b''
        for i in range(351, 401):
            data = packet(i, True)
            a += normal.feed(data, i * .01, 1700000000. + i * .01)
            blob += data
            if i % 5 == 0:
                b += batched.feed(blob, i * .01, 1700000000. + i * .01)
                blob = b''
        self.assertEqual([(e[3].vx, e[3].wz, e[3].dt) for e in a if e[0] == 'encoder'],
                         [(e[3].vx, e[3].wz, e[3].dt) for e in b if e[0] == 'encoder'])
        for kind in ['encoder', 'imu']:
            stamps = [e[1] for e in b if e[0] == kind]
            self.assertTrue(all(y > x for x, y in zip(stamps, stamps[1:])))

    def test_clock_jump_latches(self):
        s = ready_core()
        with self.assertRaisesRegex(ProtocolError, 'CLOCK_STEP'):
            s.feed(packet(351), 3.51, 1700000001. + 3.51)
        with self.assertRaises(ProtocolError):
            s.feed(packet(351), 3.51, 1700000000. + 3.51)

    def test_stale_stops_all(self):
        s = ready_core()
        with self.assertRaisesRegex(ProtocolError, 'STALE'):
            s.feed(b'', 4.1, 1700000004.1)

    def test_corruption_after_ready_rejected(self):
        s = ready_core()
        with self.assertRaisesRegex(ProtocolError, 'SYNC_LOSS'):
            s.feed(b'bad!' + packet(351), 3.51, 1700000003.51)

    def test_missing_imu_group_and_overflow(self):
        for blob in [wire(12, struct.pack('<IH', 3510000, 351)) * 2, wire(11, bytes(6))]:
            s = ready_core()
            with self.assertRaises(ProtocolError):
                s.feed(blob, 3.51, 1700000003.51)

    def test_moving_baseline_rejected(self):
        s = ready_core()
        c = UnifiedCore(s.c, 0., 1700000000.)
        with self.assertRaisesRegex(ProtocolError, 'BASELINE'):
            c.feed(packet(0, True), 0., 1700000000.)

    def test_no_old_protocol_fallback(self):
        s = ready_core()
        c = UnifiedCore(s.c, 0., 1700000000.)
        with self.assertRaisesRegex(ProtocolError, 'NO_'):
            for i in range(300):
                c.feed(wire(2, bytes(6)), i * .01, 1700000000. + i * .01)


if __name__ == '__main__':
    unittest.main()
