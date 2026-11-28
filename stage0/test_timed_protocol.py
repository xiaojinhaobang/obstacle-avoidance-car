import math
import struct
import unittest
from protocol import ProtocolError
from timed_protocol import TimedImu, HostClock, YawIntegral


def group(d, tick, seq, boot=False):
    d.feed(12, struct.pack('<IH', tick % (1 << 32), seq % 32768 | (0x8000 if boot else 0)))
    d.feed(3, struct.pack('<hhh', 0, 0, 16384))
    return d.feed(4, struct.pack('<hhh', 0, 0, 123))


class TimedTests(unittest.TestCase):
    def test_actual_153ms_batch_preserves_stamps_and_angle(self):
        d, c, y = TimedImu(), HostClock(), YawIntegral()
        stamps = []
        for i in range(101):
            s = group(d, i * 10000, i)
            receive = 10 + i * .01
            if 30 <= i <= 44:
                receive = 10.443  # Fifteen buffered samples arrive together.
            stamp, age = c.observe(s.elapsed_us, receive, receive + 1000)
            if i == 0:
                c.freeze()
            stamps.append(stamp)
            y.update(s, math.pi / 2)
        self.assertAlmostEqual(math.degrees(y.angle), 90)
        self.assertTrue(all(abs(b-a-.01) < 1e-10 for a,b in zip(stamps,stamps[1:])))
        self.assertGreater(c.max_age_seen, .14)

    def test_variable_measured_intervals_no_100hz_assumption(self):
        d, y = TimedImu(), YawIntegral()
        for i,t in enumerate([0, 8000, 21000, 30000]):
            y.update(group(d,t,i), 1)
        self.assertAlmostEqual(y.angle, .03)

    def test_counter_and_sequence_wrap(self):
        d = TimedImu()
        group(d, (1 << 32)-5000, 32767)
        s = group(d, 5000, 0)
        self.assertEqual(s.delta_us, 10000)

    def test_reboot_latches(self):
        d = TimedImu(); group(d,100000,1)
        with self.assertRaisesRegex(ProtocolError, 'REBOOT'): group(d,2000,2,True)
        with self.assertRaisesRegex(ProtocolError, 'LATCHED'): group(d,110000,2)

    def test_sequence_gap(self):
        d = TimedImu(); group(d,10000,1)
        with self.assertRaisesRegex(ProtocolError,'SEQUENCE'): group(d,30000,3)

    def test_genuine_50ms_gap_rejected(self):
        d = TimedImu(); group(d,10000,1)
        with self.assertRaisesRegex(ProtocolError,'READ_INTERVAL'): group(d,60000,2)

    def test_backwards_counter_rejected(self):
        d = TimedImu(); group(d,10000,1)
        with self.assertRaisesRegex(ProtocolError,'READ_INTERVAL'): group(d,9000,2)

    def test_missing_gyro(self):
        d = TimedImu(); d.feed(12,struct.pack('<IH',10000,1))
        d.feed(3,bytes(6))
        with self.assertRaisesRegex(ProtocolError,'INCOMPLETE'): d.feed(12,struct.pack('<IH',20000,2))

    def test_missing_accel(self):
        d = TimedImu(); d.feed(12,struct.pack('<IH',10000,1))
        with self.assertRaisesRegex(ProtocolError,'PAIRED_ACCEL'):d.feed(4,bytes(6))

    def test_old_firmware_not_silently_integrated(self):
        d = TimedImu()
        for _ in range(20):
            self.assertIsNone(d.feed(3,bytes(6)))
            self.assertIsNone(d.feed(4,bytes(6)))
        self.assertFalse(d.seen_metadata)

    def test_stale_batch_rejected(self):
        c = HostClock();c.observe(0,10,1010);c.freeze()
        with self.assertRaisesRegex(ProtocolError,'STALE'):c.observe(10000,10.7,1010.7)

    def test_host_clock_jump_rejected(self):
        c = HostClock();c.observe(0,10,1010);c.freeze()
        with self.assertRaisesRegex(ProtocolError,'CLOCK_STEP'):c.observe(10000,10.01,1011.01)

    def test_drift_future_rejected(self):
        c = HostClock();c.observe(0,10,1010);c.freeze()
        with self.assertRaisesRegex(ProtocolError,'DRIFT_OR_FUTURE'):c.observe(20000,10.01,1010.01)

    def test_encoder_overflow_rejected(self):
        with self.assertRaisesRegex(ProtocolError,'OVERFLOW'):TimedImu().feed(11,bytes(6))


if __name__ == '__main__':
    unittest.main()
