"""IMU read-time metadata and host clock mapping; independent of ROS/hardware."""
import struct
from dataclasses import dataclass
from protocol import ProtocolError


@dataclass(frozen=True)
class ImuSample:
    tick_us: int
    sequence: int
    elapsed_us: int
    delta_us: int | None
    accel: tuple
    gyro: tuple


class TimedImu:
    """Only complete 0C/03/04 groups advance the sample clock. Faults latch."""
    def __init__(self):
        self.pending = self.accel = None
        self.previous = None
        self.elapsed_us = 0
        self.failed = False
        self.seen_metadata = False
        # A corrupt/lost group is dropped and resynchronised instead of
        # latching the bridge; only real MCU events stay fatal.
        self.skipped = 0
        self.gaps = 0
        self.max_gap = 3
        self.drop_group = False

    def feed(self, ident, payload):
        if self.failed:
            raise ProtocolError('TIMED_IMU_FAULT_LATCHED')
        try:
            if ident == 0x0B:
                raise ProtocolError('MCU_ENCODER_OVERFLOW')
            if ident == 0x0C:
                if self.pending is not None:
                    # Previous group never completed (lost accel/gyro frame).
                    self.pending = self.accel = None
                    self.skipped += 1
                tick, flags = struct.unpack('<IH', payload)
                seq, boot = flags & 0x7FFF, bool(flags & 0x8000)
                if boot:
                    raise ProtocolError('MCU_REBOOT')
                dt = None
                self.drop_group = False
                if self.previous is not None:
                    old_tick, old_seq = self.previous
                    gap = (seq - old_seq) % 32768
                    if gap != 1:
                        if not 0 <= gap <= self.max_gap:
                            raise ProtocolError('IMU_SEQUENCE_GAP')
                        # Lost metadata frames: the MCU tick counter is
                        # continuous, so dt across the hole is still valid
                        # and the mapped stamp stays strictly increasing.
                        self.gaps += 1
                    dt = (tick - old_tick) % (1 << 32)
                    if not 0 < dt < 50000:
                        self.skipped += 1
                        self.drop_group = True
                        dt = None
                self.pending = tick, seq, dt
                self.seen_metadata = True
            elif ident == 3:
                if not self.seen_metadata:
                    return None  # Attach mid-stream; never infer old-format timestamps.
                if self.pending is None or self.accel is not None:
                    self.skipped += 1
                    return None
                self.accel = struct.unpack('<hhh', payload)
            elif ident == 4:
                if not self.seen_metadata:
                    return None
                if self.pending is None or self.accel is None:
                    self.skipped += 1
                    self.pending = self.accel = None
                    return None
                if self.drop_group:
                    self.pending = self.accel = None
                    self.drop_group = False
                    return None
                tick, seq, dt = self.pending
                if dt is not None:
                    self.elapsed_us += dt
                sample = ImuSample(tick, seq, self.elapsed_us, dt, self.accel, struct.unpack('<hhh', payload))
                self.previous = tick, seq
                self.pending = self.accel = None
                return sample
            return None
        except ProtocolError:
            self.failed = True
            raise


class HostClock:
    """Lower-envelope arrival offset during startup, then frozen mapping.

    ROS stamp is host wall-clock origin + measured MCU elapsed time. Initial
    one-way transport offset and oscillator drift remain measurement uncertainty.
    No assumed 100Hz, retrospective rate fitting, or changing integration dt.
    """
    def __init__(self, max_age_s=0.5):
        self.offset = self.wall_offset = None
        self.frozen = False
        self.max_age = max_age_s
        self.last_stamp = None
        self.max_age_seen = 0.0

    def observe(self, elapsed_us, receive_mono, host_wall):
        elapsed = elapsed_us * 1e-6
        candidate = receive_mono - elapsed
        if not self.frozen:
            self.offset = candidate if self.offset is None else min(self.offset, candidate)
            self.wall_offset = host_wall - receive_mono
        elif abs(host_wall - receive_mono - self.wall_offset) > 0.05:
            raise ProtocolError('HOST_CLOCK_STEP_OVER_50MS')
        mapped_mono = self.offset + elapsed
        age = receive_mono - mapped_mono
        self.max_age_seen = max(self.max_age_seen, age)
        if self.frozen and age > self.max_age:
            raise ProtocolError('TIMED_IMU_STALE_OVER_500MS')
        if self.frozen and age < -0.050:
            raise ProtocolError('MCU_HOST_CLOCK_DRIFT_OR_FUTURE_OVER_50MS')
        stamp = self.wall_offset + mapped_mono
        if self.frozen and self.last_stamp is not None and stamp <= self.last_stamp:
            raise ProtocolError('NONINCREASING_MAPPED_STAMP')
        if self.frozen:
            self.last_stamp = stamp
        return stamp, age

    def freeze(self):
        if self.offset is None:
            raise ProtocolError('NO_TIME_METADATA')
        self.frozen = True


class YawIntegral:
    def __init__(self):
        self.previous_rate = None
        self.angle = 0.0

    def update(self, sample, rate_rad_s):
        if self.previous_rate is not None and sample.delta_us is not None:
            self.angle += (self.previous_rate + rate_rad_s) * 0.5 * sample.delta_us * 1e-6
        self.previous_rate = rate_rad_s
        return self.angle
