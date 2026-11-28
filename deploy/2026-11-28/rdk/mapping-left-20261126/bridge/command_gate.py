"""Pure command lease and MCU zero-handshake gate; no I/O or ROS dependencies."""
import math
import struct


def speed_frame(left_mm_s, right_mm_s):
    if any(type(v) is not int or abs(v) > 65535 for v in (left_mm_s, right_mm_s)):
        raise ValueError('invalid wheel command')
    data = b''.join(bytes([255 if v >= 0 else 0]) + struct.pack('<H', abs(v))
                    for v in (left_mm_s, right_mm_s))
    return bytes([85, 1, 6]) + data + bytes([sum(data) & 255, 187])


ZERO_FRAME = speed_frame(0, 0)


class CommandGate:
    def __init__(self, track=.11, command_timeout=.2, status_timeout=.3,
                 wheel_limit=.04, angular_limit=.2, tx_period=.02):
        values = (track, command_timeout, status_timeout, wheel_limit, angular_limit, tx_period)
        if not all(math.isfinite(x) and x > 0 for x in values) or command_timeout >= .3 or tx_period > command_timeout:
            raise ValueError('invalid command limits or lease')
        self.track, self.command_timeout, self.status_timeout = track, command_timeout, status_timeout
        self.wheel_limit, self.angular_limit, self.tx_period = wheel_limit, angular_limit, tx_period
        self.enabled = False
        self.state, self.fault = 'DISABLED', None
        self.latest = None
        self.mcu = None
        self.handshake_requested = False
        self.handshake_sent_at = None
        self.handshake_counter = None
        self.stop_until = -math.inf
        self.next_tx = -math.inf
        self.limited = False

    def mcu_fresh(self, now):
        return self.mcu is not None and 0 <= now - self.mcu['received'] <= self.status_timeout

    def observe_mcu(self, payload, now):
        if len(payload) != 6:
            self.fail('INVALID_MCU_CONTROL_STATUS', now)
            return
        count, age_ms, state, reason = struct.unpack('<HHBB', payload)
        if state not in (0, 1, 2) or (state == 1 and age_ms >= 300):
            self.mcu = None
            if self.enabled:
                self.fail('INVALID_MCU_PERMIT', now)
            return
        self.mcu = dict(count=count, age_ms=age_ms, state=state, reason=reason, received=now)
        if (self.state == 'WAIT_ZERO' and self.handshake_sent_at is not None
                and now > self.handshake_sent_at and state == 1
                and count != self.handshake_counter):
            self.state = 'IDLE'
            self.handshake_requested = False
            self.handshake_sent_at = None

    def set_enabled(self, enabled, now):
        if type(enabled) is not bool:
            raise ValueError('enable_motion must be boolean')
        if enabled:
            if self.state == 'FAULT':
                raise ValueError('disable before re-enabling a faulted command gate')
            if self.enabled:
                return
            self.enabled, self.state = True, 'WAIT_ZERO'
            self.latest = None
            self.handshake_requested = False
            self.handshake_sent_at = None
        else:
            if self.enabled:
                self.stop_until = now + self.command_timeout
            self.enabled, self.state, self.fault = False, 'DISABLED', None
            self.latest = None
            self.handshake_requested = False
            self.handshake_sent_at = None

    def fail(self, reason, now):
        if self.state != 'FAULT':
            self.fault = reason
            self.stop_until = now + self.command_timeout
        self.state, self.latest = 'FAULT', None
        self.handshake_requested = False
        self.handshake_sent_at = None

    def receive(self, vx, wz, now, owners=1, other_components=(0., 0., 0., 0.)):
        if not self.enabled or self.state == 'FAULT':
            return False
        values = [vx, wz, *other_components]
        if len(other_components) != 4 or not all(math.isfinite(v) for v in values):
            self.fail('NONFINITE_OR_MALFORMED_TWIST', now)
            return False
        if any(v != 0 for v in other_components):
            self.fail('UNSUPPORTED_TWIST_COMPONENT', now)
            return False
        if owners != 1:
            self.fail('COMMAND_SOURCE_NOT_UNIQUE', now)
            return False
        if self.state == 'WAIT_ZERO':
            if vx == wz == 0:
                self.handshake_requested = True
                return True
            return False  # Never cache pre-handshake motion.
        scale = min(1., self.angular_limit / abs(wz)) if wz else 1.
        left, right = vx - wz * self.track / 2, vx + wz * self.track / 2
        peak = max(abs(left), abs(right))
        if peak:
            scale = min(scale, self.wheel_limit / peak)
        self.limited = scale < 1.
        self.latest = (round(left * scale * 1000), round(right * scale * 1000), now)
        self.state = 'IDLE' if vx == wz == 0 else 'ACTIVE'
        return True

    def tick(self, now, sensors_ready, owners):
        if self.enabled and self.state != 'FAULT':
            if not sensors_ready:
                self.fail('SENSOR_NOT_READY', now)
            elif owners > 1:
                self.fail('MULTIPLE_COMMAND_PUBLISHERS', now)
            elif not self.mcu_fresh(now):
                self.fail('MCU_CONTROL_STATUS_STALE_OR_MISSING', now)
            elif self.state in ('IDLE', 'ACTIVE') and self.mcu['state'] != 1:
                self.fail('MCU_PERMISSION_LOST', now)
            elif self.state == 'ACTIVE' and (owners != 1 or now - self.latest[2] >= self.command_timeout):
                self.fail('COMMAND_EXPIRED_OR_SOURCE_LOST', now)
            elif (self.state == 'WAIT_ZERO' and self.handshake_sent_at is not None
                  and now - self.handshake_sent_at >= self.status_timeout):
                self.fail('ZERO_HANDSHAKE_TIMEOUT', now)
        if now < self.next_tx:
            return None
        data = None
        if self.state in ('FAULT', 'DISABLED'):
            if now <= self.stop_until:
                data = ZERO_FRAME
        elif self.state == 'WAIT_ZERO':
            if self.handshake_requested and self.mcu_fresh(now):
                data = ZERO_FRAME
                if self.handshake_sent_at is None:
                    self.handshake_sent_at = now
                    self.handshake_counter = self.mcu['count']
        elif self.state == 'ACTIVE':
            data = speed_frame(*self.latest[:2])
        elif self.state == 'IDLE':
            data = ZERO_FRAME
        if data is not None:
            self.next_tx = now + self.tx_period
        return data

    def status(self):
        return {'state': self.state, 'enabled': self.enabled, 'fault': self.fault,
                'limited': self.limited, 'mcu': self.mcu,
                'command_age_semantics': 'monotonic age since local Twist receipt; no source timestamp',
                'mcu_counter_semantics': 'local accepted-frame count; not per-Twist ACK'}
