import math
import struct
import unittest
from straight_capture import CaptureState, frame, MAX_YAW_RAD, TARGET_M


def payload(a=0, b=0, seq=0, flags=10):
    return struct.pack('<hhBB', a, b, seq, flags)


class StraightCaptureTests(unittest.TestCase):
    def test_forward_frame(self):
        self.assertEqual(frame(40, 40).hex(), '550106ff2800ff28004ebb')

    def test_stationary_baseline_does_not_add_distance(self):
        s = CaptureState()
        s.encoder(payload(), 'baseline')
        self.assertEqual(s.distance, 0)
        with self.assertRaisesRegex(ValueError, 'BASELINE'):
            s.encoder(payload(1, 0, 1), 'baseline')

    def test_distance_target_uses_accumulated_counts(self):
        s = CaptureState()
        for seq in range(240):
            s.encoder(payload(24, 24, seq), 'motion')
        self.assertGreater(s.distance, TARGET_M)
        self.assertAlmostEqual(s.distance, 5760 * math.pi * .067 / 1456)

    def test_gap_and_reverse_are_rejected(self):
        s = CaptureState()
        s.encoder(payload(seq=0), 'baseline')
        with self.assertRaisesRegex(ValueError, 'SEQUENCE'):
            s.encoder(payload(seq=2), 'motion')
        with self.assertRaisesRegex(ValueError, 'REVERSE'):
            CaptureState().encoder(payload(-3, 0), 'motion')

    def test_speed_limit(self):
        with self.assertRaisesRegex(ValueError, 'SPEED'):
            CaptureState().encoder(payload(100, 100), 'motion')

    def test_heading_abort_and_baseline_exclusion(self):
        s = CaptureState()
        s.gyro(1, 10000, 'baseline')
        self.assertEqual(s.yaw, 0)
        with self.assertRaisesRegex(ValueError, 'HEADING'):
            s.gyro(MAX_YAW_RAD * 2, 1000000, 'motion')


if __name__ == '__main__':
    unittest.main()
