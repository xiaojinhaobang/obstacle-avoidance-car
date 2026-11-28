"""Raw wheel increments: MCU interval determines speed; arrivals never determine dt."""
import math
import struct
from dataclasses import dataclass
from protocol import ProtocolError


@dataclass(frozen=True)
class WheelSample:
    left: int
    right: int
    dt: float
    elapsed_us: int
    x: float
    y: float
    yaw: float
    vx: float
    wz: float


class EncoderVelocity:
    def __init__(self, left_radius, right_radius, track, counts_per_rev):
        values = [left_radius, right_radius, track, counts_per_rev]
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('positive finite geometry required')
        self.left_step = 2 * math.pi * left_radius / counts_per_rev
        self.right_step = 2 * math.pi * right_radius / counts_per_rev
        self.track = track
        self.previous = None
        self.elapsed_us = 0
        self.x = self.y = self.yaw = 0.
        self.failed = False
        # Occasional corrupt-yet-checksum-valid frames are skipped and
        # re-anchored instead of latching the whole bridge. A single skipped
        # interval costs 5-15 ms of motion, far less than a dead odometry.
        self.skipped = 0
        self.gaps = 0
        self.max_speed_mps = 1.0
        self.max_gap = 3

    def update(self, payload, integrate=False):
        if self.failed:
            raise ProtocolError('ENCODER_FAULT_LATCHED')
        try:
            left, right, seq, flags = struct.unpack('<hhBB', payload)
            ticks = flags & 127
            if not 0 < ticks < 100:
                self.skipped += 1
                return None
            if self.previous is not None:
                if flags & 128:
                    raise ProtocolError('MCU_REBOOT')
                gap = (seq - self.previous) % 256
                if gap != 1:
                    if gap == 0:
                        # Duplicate frame: integrating it would count the
                        # same motion twice.
                        self.skipped += 1
                        return None
                    if gap <= self.max_gap:
                        # Lost frames. This frame's own interval is still
                        # valid, so accept and integrate it; only the missing
                        # intervals' counts are unavoidably lost.
                        self.gaps += 1
                    else:
                        raise ProtocolError('ENCODER_SEQUENCE_GAP')
            dt = ticks * .005
            dl, dr = left * self.left_step, right * self.right_step
            ds, dyaw = (dl + dr) / 2, (dr - dl) / self.track
            if abs(ds) / dt > self.max_speed_mps:
                # Physically impossible for this chassis: almost certainly a
                # corrupted frame that happened to pass the checksum. Commit
                # only the sequence re-anchor, not the bogus interval.
                self.previous = seq
                self.skipped += 1
                return None
            if self.previous is not None:
                self.elapsed_us += ticks * 5000
            self.previous = seq
            if integrate:
                gain = math.sin(dyaw / 2) / (dyaw / 2) if abs(dyaw) > 1e-12 else 1.
                self.x += ds * gain * math.cos(self.yaw + dyaw / 2)
                self.y += ds * gain * math.sin(self.yaw + dyaw / 2)
                self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
            return WheelSample(left, right, dt, self.elapsed_us, self.x, self.y, self.yaw, ds / dt, dyaw / dt)
        except (ProtocolError, struct.error):
            self.failed = True
            raise

    def quantization_variances(self, dt):
        # Increment is a difference of two endpoints: variance 1/6 count^2 per wheel.
        total = self.left_step ** 2 + self.right_step ** 2
        return total / (24 * dt * dt), total / (6 * self.track ** 2 * dt * dt)
