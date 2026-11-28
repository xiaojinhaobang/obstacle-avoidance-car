import struct
import unittest
from command_gate import CommandGate, ZERO_FRAME, speed_frame


def status(count=1, state=1, age=0):
    return struct.pack('<HHBB', count, age, state, 1 if state == 1 else state)


def armed():
    g = CommandGate()
    g.observe_mcu(status(1, 0), 0.)
    g.set_enabled(True, 0.)
    g.receive(0., 0., .01)
    assert g.tick(.01, True, 1) == ZERO_FRAME
    g.observe_mcu(status(2), .02)
    assert g.state == 'IDLE'
    return g


class CommandGateTests(unittest.TestCase):
    def test_point_one_command_expires_to_zero(self):
        gate = CommandGate(wheel_limit=.1)
        gate.observe_mcu(status(1, 0), 0.)
        gate.set_enabled(True, 0.)
        gate.receive(0., 0., .01)
        self.assertEqual(gate.tick(.01, True, 1), ZERO_FRAME)
        gate.observe_mcu(status(2), .02)
        gate.receive(.1, 0., .03)
        self.assertEqual(gate.tick(.04, True, 1), speed_frame(100, 100))
        gate.observe_mcu(status(3), .22)
        self.assertEqual(gate.tick(.24, True, 1), ZERO_FRAME)
        self.assertEqual(gate.state, 'FAULT')

    def test_default_never_writes(self):
        g = CommandGate()
        self.assertFalse(g.receive(.04, 0, 0))
        self.assertIsNone(g.tick(100, False, 0))

    def test_old_firmware_cannot_enable_motion(self):
        g = CommandGate()
        g.set_enabled(True, 0)
        g.receive(0, 0, .01)
        self.assertEqual(g.tick(.01, True, 1), ZERO_FRAME)
        self.assertEqual(g.state, 'FAULT')
        self.assertFalse(g.receive(.04, 0, .02))

    def test_handshake_requires_new_zero_and_counter(self):
        g = CommandGate()
        g.observe_mcu(status(7), 0)
        g.set_enabled(True, 0)
        self.assertFalse(g.receive(.04, 0, .01))
        self.assertIsNone(g.tick(.01, True, 1))
        g.receive(0, 0, .02)
        self.assertEqual(g.tick(.02, True, 1), ZERO_FRAME)
        g.observe_mcu(status(7), .03)
        self.assertEqual(g.state, 'WAIT_ZERO')
        g.observe_mcu(status(8), .04)
        self.assertEqual(g.state, 'IDLE')

    def test_frame_vectors_forward_reverse_turn(self):
        self.assertEqual(speed_frame(40, 40).hex(), '550106ff2800ff28004ebb')
        for vx, wz, signs in [(.02, 0, (1, 1)), (-.02, 0, (0, 0)), (0, .2, (0, 1)), (-.02, .2, (0, 0))]:
            g = armed()
            g.receive(vx, wz, .03)
            f = g.tick(.04, True, 1)
            self.assertEqual((bool(f[3]), bool(f[6])), tuple(bool(x) for x in signs))

    def test_common_scaling_preserves_curvature(self):
        g = armed()
        g.receive(.04, .2, .03)
        left, right, _ = g.latest
        self.assertLessEqual(max(abs(left), abs(right)), 40)
        self.assertAlmostEqual(left / right, .029 / .051, delta=.03)
        self.assertTrue(g.limited)

    def test_deadline_checked_even_if_scheduler_late(self):
        g = armed()
        g.receive(.02, 0, .03)
        self.assertNotEqual(g.tick(.04, True, 1), ZERO_FRAME)
        g.observe_mcu(status(3), .20)
        self.assertEqual(g.tick(.231, True, 1), ZERO_FRAME)
        self.assertEqual(g.state, 'FAULT')
        self.assertIsNone(g.latest)

    def test_fault_never_replays_after_link_recovers(self):
        g = armed()
        g.receive(.02, 0, .03)
        g.tick(.04, False, 1)
        g.observe_mcu(status(10), .05)
        self.assertFalse(g.receive(.02, 0, .06))
        with self.assertRaises(ValueError):
            g.set_enabled(True, .07)
        g.set_enabled(False, .08)
        g.set_enabled(True, .09)
        self.assertIsNone(g.latest)
        self.assertEqual(g.state, 'WAIT_ZERO')

    def test_idle_does_not_timeout_upstream(self):
        g = armed()
        g.observe_mcu(status(5), 100.)
        self.assertEqual(g.tick(100., True, 0), ZERO_FRAME)
        self.assertEqual(g.state, 'IDLE')

    def test_invalid_commands_and_multiple_sources(self):
        for vx, others, owners in [(float('nan'), (0, 0, 0, 0), 1), (.02, (0, 1, 0, 0), 1), (.02, (0, 0, 0, 0), 2)]:
            g = armed()
            self.assertFalse(g.receive(vx, 0, .03, owners, others))
            self.assertEqual(g.state, 'FAULT')

    def test_heartbeat_never_outlives_lease(self):
        g = armed()
        g.receive(.02, 0, .03)
        for i in range(4, 40):
            now = i / 100
            g.observe_mcu(status(i), now)
            f = g.tick(now, True, 1)
            if now >= .23:
                self.assertIn(f, (None, ZERO_FRAME))

    def test_stale_or_revoked_mcu_permission_stops(self):
        for revoke in [False, True]:
            g = armed()
            g.receive(.02, 0, .03)
            if revoke:
                g.observe_mcu(status(4, 2, 300), .04)
            self.assertEqual(g.tick(.04 if revoke else .4, True, 1), ZERO_FRAME)
            self.assertEqual(g.state, 'FAULT')

    def test_counter_wrap_completes_zero_handshake(self):
        g = CommandGate()
        g.observe_mcu(status(65535, 0), 0)
        g.set_enabled(True, 0)
        g.receive(0, 0, .01)
        g.tick(.01, True, 1)
        g.observe_mcu(status(0), .02)
        self.assertEqual(g.state, 'IDLE')


if __name__ == '__main__':
    unittest.main()
