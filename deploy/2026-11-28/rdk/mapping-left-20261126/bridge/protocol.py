"""Wire format and SE(2) integration, independent of ROS and hardware."""
import math
import struct


class ProtocolError(RuntimeError):
    pass


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.discarded = 0

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= 11:
            f = self.buffer[:11]
            if f[0] == 0x55 and f[2] == 6 and f[10] == 0xBB and sum(f[3:9]) % 256 == f[9]:
                result.append((f[1], bytes(f[3:9])))
                del self.buffer[:11]
            else:
                self.discarded += 1
                del self.buffer[0]
        return result


class EncoderStream:
    def __init__(self, left_radius, right_radius, track, ticks_per_rev):
        if min(left_radius, right_radius, track, ticks_per_rev) <= 0:
            raise ValueError('positive geometry required')
        self.left_step = 2 * math.pi * left_radius / ticks_per_rev
        self.right_step = 2 * math.pi * right_radius / ticks_per_rev
        self.track = track
        self.seq = self.stamp = None
        self.x = self.y = self.yaw = 0.0
        self.failed = False

    def update(self, payload, stamp):
        if self.failed:
            raise ProtocolError('latched fault: restart after investigation')
        left, right, seq, flags = struct.unpack('<hhBB', payload)
        ticks, boot = flags & 0x7F, bool(flags & 0x80)
        try:
            if not ticks:
                raise ProtocolError('zero MCU sampling interval')
            if self.seq is None:
                self.seq, self.stamp = seq, stamp
                return None  # Establish host origin; never invent first dt.
            if boot:
                raise ProtocolError('MCU reboot during acquisition')
            if (seq - self.seq) % 256 != 1:
                raise ProtocolError('missing, duplicated or reordered encoder packet')
            dt = stamp - self.stamp
            if not 0 < dt < 0.5:
                raise ProtocolError('invalid host timestamp interval')
            nominal = ticks * 0.005
            if not 0.5 < dt / nominal < 2.0:
                raise ProtocolError('host receive timing inconsistent with MCU interval')
            dl, dr = left * self.left_step, right * self.right_step
            ds, dyaw = (dl + dr) / 2, (dr - dl) / self.track
            # Exact differential-drive arc integration (not Euler corner cutting).
            gain = math.sin(dyaw / 2) / (dyaw / 2) if abs(dyaw) > 1e-12 else 1.0
            self.x += ds * gain * math.cos(self.yaw + dyaw / 2)
            self.y += ds * gain * math.sin(self.yaw + dyaw / 2)
            self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
            self.seq, self.stamp = seq, stamp
            return self.x, self.y, self.yaw, ds / dt, dyaw / dt, dt, left, right
        except ProtocolError:
            self.failed = True
            raise


class StartupTimebase:
    """Receive-time initialization gate; never timestamps buffered motion as fresh."""
    def __init__(self, required_intervals=3):
        self.required = required_intervals
        self.previous = None
        self.valid_intervals = 0
        self.excluded_counts = [0, 0]
        self.frames = 0
        self.ready = False

    def observe(self, payload, stamp):
        left, right, seq, flags = struct.unpack('<hhBB', payload)
        ticks, boot = flags & 127, bool(flags & 128)
        if not ticks:
            raise ProtocolError('zero MCU sampling interval during initialization')
        self.frames += 1
        self.excluded_counts[0] += left
        self.excluded_counts[1] += right
        if self.previous is not None:
            old_seq, old_stamp = self.previous
            dt = stamp - old_stamp
            valid = not boot and (seq-old_seq) % 256 == 1 and 0 < dt < 0.5 and 0.5 < dt/(ticks*0.005) < 2.0
            self.valid_intervals = self.valid_intervals + 1 if valid else 0
        self.previous = seq, stamp
        self.ready = self.valid_intervals >= self.required
        return self.ready
