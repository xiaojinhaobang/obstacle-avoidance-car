"""Timestamped gyro integration for a bounded right-turn candidate."""
import math


class TurnTracker:
    def __init__(self):
        self.last_stamp = None
        self.last_rate = None
        self.angle = 0.0

    def add(self, stamp, rate):
        if not math.isfinite(stamp) or not math.isfinite(rate):
            raise ValueError('nonfinite IMU sample')
        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if not 0 < dt <= .1:
                raise ValueError('IMU timestamp gap or reversal')
            self.angle += (self.last_rate + rate) * .5 * dt
        self.last_stamp, self.last_rate = stamp, rate

    @property
    def reached(self):
        return self.angle <= -math.pi / 2
