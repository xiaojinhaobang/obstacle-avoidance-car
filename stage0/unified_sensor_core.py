"""Pure unified decoder and latched readiness gates; no ROS, serial writes or TF."""
import math
import statistics
import struct
from protocol import Parser, ProtocolError
from timed_protocol import TimedImu, HostClock
from encoder_velocity import EncoderVelocity


class UnifiedCore:
    def __init__(self, config, mono, wall, *, clock_factory=HostClock):
        self.c = config
        self.parser, self.imu = Parser(), TimedImu()
        self.wheels = EncoderVelocity(config['left_radius_m'], config['right_radius_m'],
                                      config['track_m'], config['counts_per_revolution'])
        self.clocks = {kind: clock_factory(config['max_age_s']) for kind in ('encoder', 'imu')}
        self.began = mono
        self.wall_offset = wall - mono
        self.last = {'encoder': None, 'imu': None, 'diagnostic': None}
        self.counts = {'encoder': 0, 'imu': 0, 'diagnostic': 0}
        self.baseline_z = []
        self.ready = False
        self.fault = None
        self.clock_fault_detail = None
        self.discard_at_ready = None
        self.discarded_after_ready = 0
        self.published = {'encoder': 0, 'imu': 0}

    def fail(self, reason):
        if self.fault is None:
            self.fault = str(reason)
        raise ProtocolError(self.fault)

    def observe_clock(self, stream, elapsed_us, mono, wall):
        clock = self.clocks[stream]
        try:
            return clock.observe(elapsed_us, mono, wall)
        except ProtocolError:
            age = None if clock.offset is None else mono - (clock.offset + elapsed_us * 1e-6)
            self.clock_fault_detail = {
                'stream': stream,
                'elapsed_us': elapsed_us,
                'receive_mono': mono,
                'age_ms': None if age is None else 1000 * age,
                'last_stamp': clock.last_stamp,
            }
            raise

    def check(self, mono, wall):
        if self.fault:
            raise ProtocolError(self.fault)
        if abs(wall - mono - self.wall_offset) > .05:
            self.fail('HOST_CLOCK_STEP_OVER_50MS')
        for kind in ('encoder', 'imu', 'diagnostic'):
            limit = max(2.5, self.c['max_age_s']) if kind == 'diagnostic' else self.c['max_age_s']
            last = self.last[kind]
            if last is None and mono - self.began > 2.5:
                self.fail('NO_' + kind.upper() + '_DATA')
            if last is not None and mono - last > limit:
                self.fail(kind.upper() + '_STREAM_STALE')

    def feed(self, data, mono, wall):
        self.check(mono, wall)
        events = []
        discard_before = self.parser.discarded
        try:
            frames = self.parser.feed(data)
            for ident, payload in frames:
                if ident == 9:
                    if payload[0] != 56 or payload[1] != 1:
                        self.fail('IMU_IDENTITY_OR_STATUS_FAILED')
                    self.last['diagnostic'] = mono
                    self.counts['diagnostic'] += 1
                sample = self.imu.feed(ident, payload)
                if ident == 10:
                    w = self.wheels.update(payload, self.ready)
                    if w is None:
                        continue  # corrupt/lost interval dropped by decoder
                    self.last['encoder'] = mono
                    self.counts['encoder'] += 1
                    stamp, age = self.observe_clock('encoder', w.elapsed_us, mono, wall)
                    if not self.ready and (w.left or w.right):
                        self.fail('WHEEL_MOVEMENT_DURING_BASELINE')
                    if self.ready:
                        events.append(('encoder', stamp, age, w))
                if sample is not None:
                    self.last['imu'] = mono
                    self.counts['imu'] += 1
                    stamp, age = self.observe_clock('imu', sample.elapsed_us, mono, wall)
                    g = [math.radians(x * self.c['gyro_range_dps'] / 32768) - b
                         for x, b in zip(sample.gyro, self.c['gyro_bias_rad_s'])]
                    if not self.ready:
                        self.baseline_z.append(math.degrees(g[2]))
                    else:
                        events.append(('imu', stamp, age, (sample, g)))
            if self.ready:
                burst = self.parser.discarded - discard_before
                if burst:
                    self.discarded_after_ready += burst
                    # A corrupted frame boundary costs ~11-22 bytes and is
                    # followed by valid frames. Only a sustained garbage
                    # stream (no valid frame in the same read) is fatal.
                    if not frames and burst >= 128:
                        self.fail('PARSER_DESYNC_PERSISTENT')
            if not self.ready and mono - self.began >= self.c['baseline_seconds']:
                if self.counts['encoder'] < 30 or len(self.baseline_z) < 200 or not self.counts['diagnostic']:
                    self.fail('BASELINE_DATA_INSUFFICIENT')
                if abs(statistics.mean(self.baseline_z)) >= .02:
                    self.fail('STATIC_Z_BIAS_EXCEEDS_0_02_DEG_S')
                for clock in self.clocks.values():
                    clock.freeze()
                self.ready = True
                self.discard_at_ready = self.parser.discarded
            for kind, *_ in events:
                self.published[kind] += 1
            return events
        except (ProtocolError, struct.error) as exc:
            self.fail(exc)

    def status(self):
        return {'state': self.fault or ('READY' if self.ready else 'BASELINE'),
                'fault': self.fault, 'received': self.counts, 'published': self.published,
                'clock_fault_detail': self.clock_fault_detail,
                'discarded_bytes': self.parser.discarded,
                'discarded_after_ready': self.discarded_after_ready,
                'skipped': {'encoder': self.wheels.skipped, 'imu': self.imu.skipped},
                'baseline_z_mean_deg_s': statistics.mean(self.baseline_z) if self.baseline_z else None,
                'clock_backward_correction_ms': {
                    kind: 1000 * getattr(clock, 'correction_s', 0.) for kind, clock in self.clocks.items()
                },
                'encoder_timestamp_semantics': 'relative MCU interval-end clock anchored independently to earliest host arrival; unknown initial phase/transport offset',
                'imu_timestamp_semantics': 'MCU I2C read-start mapped to host; not internal ADC sample time',
                'fusion_ready': False, 'ground_geometry_calibrated': False,
                'motor_commands_sent': False, 'tf_published': False}
