"""Keep encoder timestamps tied to host time as the MCU clock drifts."""

from timed_protocol import HostClock


class EncoderClock(HostClock):
    # Correct gradual early drift only. An abrupt jump still reaches HostClock's
    # future-stamp check. Never move the clock forward to hide delayed frames.
    max_slew = 500e-6

    def __init__(self, max_age_s):
        super().__init__(max_age_s)
        self.previous_receive = None
        self.correction_s = 0.0

    def observe(self, elapsed_us, receive_mono, host_wall):
        if self.frozen and self.previous_receive is not None:
            future_s = self.offset + elapsed_us * 1e-6 - receive_mono
            since_last = max(0.0, receive_mono - self.previous_receive)
            correction = min(max(0.0, future_s), since_last * self.max_slew)
            self.offset -= correction
            self.correction_s += correction
        stamp, age = super().observe(elapsed_us, receive_mono, host_wall)
        self.previous_receive = receive_mono
        return stamp, age
