"""Pair encoder deltas and signed TIM3 PWM means from one MCU interval."""

import struct


ENCODER_FRAME = 0x0A
PWM_FRAME = 0x0E
MOTOR_TIMER_PERIOD_COUNTS = 7200
TARGET_MODES = {
    'nonzero_target': 1,
    'zero_target_while_permitted': 2,
    'no_permit': 4,
}


class PwmCapture:
    def __init__(self):
        self.pending_encoder = None
        self.rows = []
        self.initial_unpaired_pwm = 0
        self.invalid_pairs = 0
        self.missing_pwm = 0

    def observe(self, frame_id, payload, received_mono):
        if frame_id not in (ENCODER_FRAME, PWM_FRAME):
            return
        left, right, sequence, flags = struct.unpack('<hhBB', payload)
        if frame_id == ENCODER_FRAME:
            if self.pending_encoder is not None:
                self.missing_pwm += 1
            self.pending_encoder = (received_mono, left, right, sequence, flags)
            return

        pending = self.pending_encoder
        self.pending_encoder = None
        if pending is None:
            if self.rows or self.initial_unpaired_pwm:
                self.invalid_pairs += 1
            else:
                self.initial_unpaired_pwm += 1
            return
        encoder_mono, left_counts, right_counts, encoder_sequence, encoder_flags = pending
        ticks = encoder_flags & 0x7F
        if (sequence != encoder_sequence or not ticks or not 1 <= flags <= 7
                or max(abs(left), abs(right)) > MOTOR_TIMER_PERIOD_COUNTS):
            self.invalid_pairs += 1
            return
        self.rows.append([encoder_mono, received_mono, sequence, ticks, bool(encoder_flags & 0x80),
                          left_counts, right_counts, left, right, flags])

    def ready(self, now):
        return (bool(self.rows) and self.invalid_pairs == self.missing_pwm == 0
                and 0. <= now - self.rows[-1][1] <= .25)

    def report(self):
        return {
            'definition': 'mean signed TIM3 compare difference in wheel coordinates across the encoder interval',
            'timer_period_counts': MOTOR_TIMER_PERIOD_COUNTS,
            'target_mode_bits': TARGET_MODES,
            'mcu_tick_s': .005,
            'initial_unpaired_pwm': self.initial_unpaired_pwm,
            'invalid_pairs': self.invalid_pairs,
            'missing_pwm': self.missing_pwm,
            'pending_encoder_at_close': self.pending_encoder is not None,
            'fields': ['encoder_receive_mono_s', 'pwm_receive_mono_s', 'encoder_sequence',
                       'interval_ticks', 'encoder_boot', 'left_encoder_counts', 'right_encoder_counts',
                       'left_pwm_mean', 'right_pwm_mean', 'target_mode_mask'],
            'rows': self.rows,
        }
